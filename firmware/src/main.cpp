// Ottomon firmware for ESP32-S3 boards (XIAO ESP32S3, ESP32-S3-Zero / SuperMini).
//
// Four SG90 servos (two hips, two ankles), an optional piezo buzzer and an
// optional touch pad in the head. The robot opens its own Wi-Fi network and
// serves a control page at http://192.168.4.1; the same commands work over USB serial.
#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>

#include "gait.h"
#include "page.h"
#include "pins.h"

// ---------------------------------------------------------------------------
// servos
// ---------------------------------------------------------------------------
enum Joint { HIP_L, HIP_R, ANKLE_L, ANKLE_R, JOINTS };
static const char *const JOINT_NAMES[JOINTS] = {"hipL", "hipR", "ankleL", "ankleR"};
static const uint8_t SERVO_PIN[JOINTS] = {PIN_HIP_L, PIN_HIP_R, PIN_ANKLE_L, PIN_ANKLE_R};
// Which way each servo turns for a positive joint angle, for an SG90 that turns
// counter-clockwise (seen from the horn) as the pulse gets longer. Servos that
// turn the other way are handled with the "reverse" setting, not by editing this.
static const int8_t SERVO_DIR[JOINTS] = {-1, +1, +1, -1};

static const float US_PER_DEG = 10.6f;  // SG90: about 500-2400 us over 180 degrees
static const int US_CENTRE = 1500, US_MIN = 600, US_MAX = 2400;
static const int TRIM_MAX_DEG = 20;
static const int PWM_HZ = 50, PWM_BITS = 14;
static const uint8_t SERVO_CH[JOINTS] = {2, 3, 4, 5};  // LEDC channels; 0 is the buzzer
static const uint8_t BUZZER_CH = 0;

static int8_t trimDeg[JOINTS] = {0, 0, 0, 0};
static bool reversed[JOINTS] = {false, false, false, false};
static bool servosOn = false;
static Pose current = {0, 0, 0, 0};

static void pwmAttach(uint8_t pin, uint8_t channel, uint32_t hz, uint8_t bits) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, hz, bits, channel);
#else
  ledcSetup(channel, hz, bits);
  ledcAttachPin(pin, channel);
#endif
}

static void pwmDuty(uint8_t pin, uint8_t channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

static void pwmTone(uint8_t pin, uint8_t channel, uint32_t hz) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWriteTone(pin, hz);
#else
  (void)pin;
  ledcWriteTone(channel, hz);
#endif
}

static int jointToUs(int j, float deg) {
  const float dir = SERVO_DIR[j] * (reversed[j] ? -1 : 1);
  const int us = US_CENTRE + (int)lroundf(dir * (deg + trimDeg[j]) * US_PER_DEG);
  return constrain(us, US_MIN, US_MAX);
}

static void writeUs(int j, int us) { pwmDuty(SERVO_PIN[j], SERVO_CH[j], (uint32_t)us * (1u << PWM_BITS) / (1000000 / PWM_HZ)); }

static void writePose(Pose p) {
  current = clampPose(p);
  if (!servosOn) return;
  const float deg[JOINTS] = {current.hipL, current.hipR, current.ankleL, current.ankleR};
  for (int j = 0; j < JOINTS; j++) writeUs(j, jointToUs(j, deg[j]));
}

// Servos are switched on one after another so their start-up currents do not add up.
static void servosEnable() {
  if (servosOn) return;
  const float deg[JOINTS] = {current.hipL, current.hipR, current.ankleL, current.ankleR};
  for (int j = 0; j < JOINTS; j++) {
    writeUs(j, jointToUs(j, deg[j]));
    delay(120);
  }
  servosOn = true;
}

static void servosRelax() {
  for (int j = 0; j < JOINTS; j++) pwmDuty(SERVO_PIN[j], SERVO_CH[j], 0);
  servosOn = false;
}

// ---------------------------------------------------------------------------
// settings
// ---------------------------------------------------------------------------
static Preferences prefs;
static float speedScale = 1.0f;  // 0.6 slow .. 1.6 fast
static String apPassword = "ottomon-walk";
static bool touchEnabled = true;

static void loadSettings() {
  prefs.begin("ottomon", false);
  for (int j = 0; j < JOINTS; j++) {
    trimDeg[j] = constrain(prefs.getChar((String("trim") + j).c_str(), 0), -TRIM_MAX_DEG, TRIM_MAX_DEG);
    reversed[j] = prefs.getBool((String("rev") + j).c_str(), false);
  }
  speedScale = constrain(prefs.getFloat("speed", 1.0f), 0.6f, 1.6f);
  apPassword = prefs.getString("pass", apPassword);
  touchEnabled = prefs.getBool("touch", true);
}

static void saveSettings() {
  for (int j = 0; j < JOINTS; j++) {
    prefs.putChar((String("trim") + j).c_str(), trimDeg[j]);
    prefs.putBool((String("rev") + j).c_str(), reversed[j]);
  }
  prefs.putFloat("speed", speedScale);
  prefs.putBool("touch", touchEnabled);
}

// ---------------------------------------------------------------------------
// LED and buzzer
// ---------------------------------------------------------------------------
static void led(uint8_t r, uint8_t g, uint8_t b) {
#if defined(OTTOMON_RGB_LED)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(PIN_LED, r, g, b);
#else
  neopixelWrite(PIN_LED, r, g, b);
#endif
#else
  digitalWrite(PIN_LED, (r || g || b) ? LOW : HIGH);  // XIAO: the LED is on when the pin is low
#endif
}

struct Note {
  uint16_t hz, ms;
};
static const Note CHIRP_HELLO[] = {{1319, 90}, {1760, 90}, {2093, 140}, {0, 0}};
static const Note CHIRP_HAPPY[] = {{1568, 70}, {2093, 70}, {1568, 70}, {2637, 160}, {0, 0}};
static const Note CHIRP_PURR[] = {{220, 60}, {0, 40}, {220, 60}, {0, 40}, {247, 60}, {0, 40}, {220, 120}, {0, 0}};
static const Note CHIRP_OK[] = {{1760, 60}, {0, 0}};
static const Note *tune = nullptr;
static uint32_t noteEnds = 0;

static void play(const Note *t) {
  tune = t;
  noteEnds = 0;
}

static void buzzerTask(uint32_t now) {
  if (!tune || (noteEnds && (int32_t)(now - noteEnds) < 0)) return;
  if (tune->ms == 0) {  // end of tune
    pwmTone(PIN_BUZZER, BUZZER_CH, 0);
    tune = nullptr;
    return;
  }
  pwmTone(PIN_BUZZER, BUZZER_CH, tune->hz);
  noteEnds = now + tune->ms;
  tune++;
}

// ---------------------------------------------------------------------------
// move engine: one move at a time, eased in and out, never blocking
// ---------------------------------------------------------------------------
static Move activeMove = MOVE_HOME, queuedMove = MOVE_HOME;
static float queuedCycles = 0, cyclesLeft = 0, phase = 0, gain = 0;
static bool calibrating = false;  // servos held at the trimmed centre for fitting horns
static uint32_t lastStep = 0, lastActivity = 0;
static const float RAMP_PER_S = 2.5f;           // gain change per second
static const uint32_t RELAX_AFTER_MS = 45000;   // stop holding the servos when idle

static void startMove(Move m, float cycles) {
  calibrating = false;
  lastActivity = millis();
  if (m != MOVE_HOME && m == activeMove && queuedMove == activeMove && queuedCycles == 0 && cyclesLeft > 0) {
    cyclesLeft = cycles;  // already doing it: keep going without a break
    return;
  }
  queuedMove = m;
  queuedCycles = cycles;
}

static void stopMove() { startMove(MOVE_HOME, 0); }

static void engineTask(uint32_t now) {
  const float dt = min((now - lastStep) / 1000.0f, 0.05f);  // a long pause must not become a jump
  lastStep = now;
  if (calibrating) return;
  const bool wantChange = queuedMove != activeMove || queuedCycles > 0;
  const bool running = activeMove != MOVE_HOME && cyclesLeft > 0 && !wantChange;
  gain += (running ? 1 : -1) * RAMP_PER_S * dt;
  gain = clampf(gain, 0, 1);
  if (activeMove != MOVE_HOME && gain > 0) {
    const float dphase = dt * 1000.0f * speedScale / MOVE_PERIOD_MS[activeMove];
    phase += dphase;
    if (running) cyclesLeft -= dphase;
    servosEnable();
    writePose(movePose(activeMove, phase, gain));
    lastActivity = now;
    return;
  }
  // at rest: pick up the next move, or stand
  if (wantChange) {
    activeMove = queuedMove;
    cyclesLeft = queuedCycles;
    queuedCycles = 0;
    phase = 0;
    gain = 0;
    if (activeMove != MOVE_HOME) {
      gain = 0.02f;
      return;
    }
  } else if (activeMove != MOVE_HOME) {
    activeMove = queuedMove = MOVE_HOME;
  }
  if (servosOn && now - lastActivity > RELAX_AFTER_MS) {
    servosRelax();
  } else if (servosOn) {
    writePose({0, 0, 0, 0});
  }
}

// ---------------------------------------------------------------------------
// touch pad
// ---------------------------------------------------------------------------
static float touchBase = 0;
static bool touching = false, held = false;
static uint32_t touchSince = 0, lastTouchRead = 0;

static void touchTask(uint32_t now) {
  if (!touchEnabled || now - lastTouchRead < 25) return;
  lastTouchRead = now;
  const float v = (float)touchRead(PIN_TOUCH);
  if (touchBase == 0) touchBase = v;
  const bool hit = v > touchBase * 1.25f;  // on the ESP32-S3 the reading rises when touched
  if (!hit) touchBase += (v - touchBase) * 0.02f;
  if (hit && !touching) {
    touching = true;
    held = false;
    touchSince = now;
  } else if (hit && touching && !held && now - touchSince > 900) {  // long press: a happy bounce
    held = true;
    play(CHIRP_PURR);
    startMove(MOVE_BOUNCE, 4);
  } else if (!hit && touching) {
    touching = false;
    if (!held && now - touchSince > 40) {  // tap: hello
      play(CHIRP_HAPPY);
      startMove(MOVE_SHIMMY, 4);
    }
  }
}

// ---------------------------------------------------------------------------
// commands (shared by the web page and the serial port)
// ---------------------------------------------------------------------------
static int jointIndex(const String &s) {
  for (int j = 0; j < JOINTS; j++)
    if (s.equalsIgnoreCase(JOINT_NAMES[j]) || s == String(j)) return j;
  return -1;
}

static int moveIndex(const String &s) {
  for (int m = 0; m < MOVE_COUNT; m++)
    if (s.equalsIgnoreCase(MOVE_NAMES[m])) return m;
  return -1;
}

static String stateJson() {
  String s = "{\"move\":\"";
  s += MOVE_NAMES[activeMove];
  s += "\",\"servos\":";
  s += servosOn ? "true" : "false";
  s += ",\"calibrating\":";
  s += calibrating ? "true" : "false";
  s += ",\"speed\":" + String(speedScale, 2);
  s += ",\"touch\":";
  s += touchEnabled ? "true" : "false";
  s += ",\"pose\":[" + String(current.hipL, 1) + "," + String(current.hipR, 1) + "," + String(current.ankleL, 1) + "," +
       String(current.ankleR, 1) + "]";
  s += ",\"trim\":[";
  for (int j = 0; j < JOINTS; j++) s += String((int)trimDeg[j]) + (j < JOINTS - 1 ? "," : "");
  s += "],\"reverse\":[";
  for (int j = 0; j < JOINTS; j++) s += String(reversed[j] ? 1 : 0) + (j < JOINTS - 1 ? "," : "");
  s += "]}";
  return s;
}

// Hold every servo at its trimmed centre: the position in which the horns are fitted.
static void centreForAssembly() {
  activeMove = queuedMove = MOVE_HOME;
  queuedCycles = cyclesLeft = gain = 0;
  calibrating = true;
  current = {0, 0, 0, 0};
  servosEnable();
  writePose(current);
}

static const char HELP[] =
    "forward|back|left|right|sway|bounce|shimmy [cycles]   move (default 4 cycles)\n"
    "stop | home            finish and stand\n"
    "centre                 hold all servos at centre (fit the horns in this state)\n"
    "relax                  stop driving the servos\n"
    "pose hL hR aL aR       go to joint angles in degrees (clamped to the safe range)\n"
    "trim <joint> <deg>     joint = hipL hipR ankleL ankleR, -20..20\n"
    "rev <joint> 0|1        reverse a servo that turns the wrong way\n"
    "speed <0.6..1.6>       walking speed\n"
    "touch 0|1              touch pad off / on\n"
    "pass <password>        new Wi-Fi password (8+ characters, applies after reset)\n"
    "save                   keep trims, reversals, speed and touch setting\n"
    "status                 print the current state\n";

static String runCommand(String line) {
  line.trim();
  if (!line.length()) return "";
  String w[5];
  int n = 0;
  while (line.length() && n < 5) {
    const int sp = line.indexOf(' ');
    w[n++] = sp < 0 ? line : line.substring(0, sp);
    line = sp < 0 ? "" : line.substring(sp + 1);
    line.trim();
  }
  const String &c = w[0];
  const int m = moveIndex(c);
  if (c == "stop" || c == "home") {
    stopMove();
  } else if (m > 0) {
    const float cycles = n > 1 ? clampf(w[1].toFloat(), 0.5f, 50) : 4;
    startMove((Move)m, cycles);
  } else if (c == "centre" || c == "center") {
    centreForAssembly();
  } else if (c == "relax") {
    stopMove();
    calibrating = true;  // stay off until the next move
    servosRelax();
  } else if (c == "pose" && n == 5) {
    centreForAssembly();
    writePose({w[1].toFloat(), w[2].toFloat(), w[3].toFloat(), w[4].toFloat()});
  } else if (c == "trim" && n == 3 && jointIndex(w[1]) >= 0) {
    trimDeg[jointIndex(w[1])] = constrain(w[2].toInt(), -TRIM_MAX_DEG, TRIM_MAX_DEG);
    if (servosOn) writePose(current);
  } else if (c == "rev" && n == 3 && jointIndex(w[1]) >= 0) {
    reversed[jointIndex(w[1])] = w[2].toInt() != 0;
    if (servosOn) writePose(current);
  } else if (c == "speed" && n == 2) {
    speedScale = clampf(w[1].toFloat(), 0.6f, 1.6f);
  } else if (c == "touch" && n == 2) {
    touchEnabled = w[1].toInt() != 0;
  } else if (c == "pass" && n == 2) {
    if (w[1].length() < 8 || w[1].length() > 63) return "error: the password needs 8 to 63 characters\n";
    prefs.putString("pass", w[1]);
    return "ok, the new password applies after a reset\n";
  } else if (c == "save") {
    saveSettings();
    play(CHIRP_OK);
  } else if (c == "status") {
    return stateJson() + "\n";
  } else if (c == "help") {
    return HELP;
  } else {
    return "error: unknown command, try help\n";
  }
  return "ok\n";
}

// ---------------------------------------------------------------------------
// Wi-Fi and web page
// ---------------------------------------------------------------------------
static WebServer server(80);

static void setupWeb() {
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char ssid[20];
  snprintf(ssid, sizeof(ssid), "Ottomon-%02X%02X", mac[4], mac[5]);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, apPassword.c_str());
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE_HTML); });
  server.on("/api/state", HTTP_GET, []() { server.send(200, "application/json", stateJson()); });
  server.on("/api/cmd", HTTP_POST, []() {
    const String reply = runCommand(server.arg("c"));
    server.send(reply.startsWith("error") ? 400 : 200, "application/json", stateJson());
  });
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
  Serial.printf("Wi-Fi network %s, page at http://%s\n", ssid, WiFi.softAPIP().toString().c_str());
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
#if !defined(OTTOMON_RGB_LED)
  pinMode(PIN_LED, OUTPUT);
#endif
  led(0, 0, 40);
  loadSettings();
  pwmAttach(PIN_BUZZER, BUZZER_CH, 2000, 10);
  pwmTone(PIN_BUZZER, BUZZER_CH, 0);
  for (int j = 0; j < JOINTS; j++) {
    pwmAttach(SERVO_PIN[j], SERVO_CH[j], PWM_HZ, PWM_BITS);
    pwmDuty(SERVO_PIN[j], SERVO_CH[j], 0);
  }
  servosEnable();  // stand up
  setupWeb();
  play(CHIRP_HELLO);
  lastStep = lastActivity = millis();
  led(0, 40, 0);
}

void loop() {
  static String line;
  static uint32_t lastTick = 0, lastBlink = 0;
  const uint32_t now = millis();
  server.handleClient();
  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      Serial.print(runCommand(line));
      line = "";
    } else if (line.length() < 80) {
      line += ch;
    }
  }
  buzzerTask(now);
  touchTask(now);
  if (now - lastTick >= 20) {  // one servo frame
    lastTick = now;
    engineTask(now);
  }
  if (now - lastBlink >= 500) {  // heartbeat: green standing, amber moving, dim when relaxed
    lastBlink = now;
    static bool on = false;
    on = !on;
    if (activeMove != MOVE_HOME) led(on ? 40 : 0, on ? 20 : 0, 0);
    else if (servosOn) led(0, on ? 40 : 8, 0);
    else led(0, on ? 6 : 0, 0);
  }
}
