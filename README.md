# Ottomon

A walking creature the size of an Otto robot: 84 mm wide, 109 mm tall, two legs, four micro
servos and an ESP32-S3. The look is its own (a droplet body with ears, tail and three-toed feet),
not a copy of any existing character.

![Ottomon](docs/img/three_quarter.png)

| | |
|---|---|
| ![front](docs/img/front.png) | ![inside](docs/img/inside.png) |

Everything is generated from one parametric model (`cad/ottomon.py`). The STL files in `stl/` are
checked by a test bench (`tests/verify.py`, results in [docs/test_report.md](docs/test_report.md))
and sliced with PrusaSlicer. Read "What was tested, and what was not" before you print.

## Parts to buy

- 4 micro servos, SG90 size (case 22.2-23.1 x 11.8-12.6 mm), with their single-arm horns and screws.
- 1 ESP32-S3 board: Seeed XIAO ESP32S3, or Waveshare ESP32-S3-Zero / S3 SuperMini.
  A DevKitC-size board does not fit.
- Power, one of:
  - a USB-C cable to a power bank or charger, through the door at the back;
  - a 1S LiPo up to 25 x 35 x 10 mm in the bay under the board, with a 5 V boost module (1.5 A or more).
- A 470 uF capacitor across the servo supply. It stops the board resetting when the servos start.
- Optional: a passive piezo buzzer (12 mm), a strip of copper tape for the touch pad,
  two M2 x 6 self-tapping screws to lock the lid, a small zip tie for the battery, a drop of glue
  for the ears, tail and eyes.

## Print

PLA, 0.4 mm nozzle, 0.2 mm layers, 3 perimeters, 15 % infill, **no supports**, part cooling on.
Every file is already in its print orientation. All fit on a 180 mm bed.

| File | Qty | Colour | Filament | Time |
|---|---|---|---|---|
| `fit_coupon.stl` | 1 | any | 5.5 g | 34 min |
| `body_tub.stl` | 1 | body | 36 g | 3 h 26 min |
| `body_dome.stl` | 1 | body | 24 g | 1 h 42 min |
| `foot_left.stl`, `foot_right.stl` | 1 each | accent | 10.4 g each | 65 min each |
| `leg_left.stl`, `leg_right.stl` | 1 each | accent | 2.6 g each | 23 min each |
| `ear_left.stl`, `ear_right.stl` | 1 each | accent | 1.3 g each | 8 min each |
| `tail.stl` | 1 | accent | 1.0 g | 6 min |
| `eye_inlay.stl` | 2 | black | 0.1 g each | 1 min each |
| `carrier_xiao_esp32s3.stl` **or** `carrier_esp32s3_zero.stl` | 1 | any | 1.2 g | 10 min |

Left and right are the robot's own left and right.

**Print `fit_coupon.stl` first.** It has one servo pocket with its screw holes and one horn socket.
A servo must drop into the pocket and sit on its tabs; a horn must press into the socket with its
arm in the channel. If either is too tight or too loose, change `POCKET_L`, `POCKET_W`,
`HUB_HOLE_D` or `HORN_CLR` at the top of `cad/ottomon.py` and rebuild (see "Rebuild").

The slicer raises one note: each foot has a 23 mm bridge over the servo tunnel. It is a plain
bridge with a wall under both ends, and the tunnel has 0.3 mm of headroom for it to sag into.

## Wiring

| Wire | Board pin |
|---|---|
| Left hip servo signal | GPIO1 (XIAO D0) |
| Right hip servo signal | GPIO2 (XIAO D1) |
| Left ankle servo signal | GPIO3 (XIAO D2) |
| Right ankle servo signal | GPIO4 (XIAO D3) |
| Buzzer + (other leg to GND) | GPIO7 (XIAO D8) |
| Touch pad (copper tape inside the head) | GPIO8 (XIAO D9) |
| All servo red wires, capacitor + | 5 V |
| All servo brown wires, capacitor - | GND |

On USB power the 5 V pin carries the USB supply. With a battery, the boost module's 5 V output
goes to the same pin; follow your board's own notes on feeding it.

## Firmware

```bash
cd firmware && uvx platformio run -e xiao_esp32s3 -t upload
```

Use `-e esp32s3_zero` for the ESP32-S3-Zero or SuperMini. The pins are in `firmware/include/pins.h`.

After a reset the robot stands up and opens a Wi-Fi network called `Ottomon-XXXX`
(password `ottomon-walk`; change it with the serial command `pass <new password>`).
Join it and open `http://192.168.4.1`: walk, turn, sway, bounce, shimmy, speed, and the setup tools.
The same commands work over USB serial at 115200 baud; type `help`.

A tap on the touch pad gets a chirp and a shimmy, a long press a purr and a bounce. If you fit no
touch pad and the robot reacts on its own, send `touch 0` and `save`.

The servos are released after 45 seconds of standing still and pick up again on the next move.

## Assembly

1. **Centre the servos first.** Flash the board, plug in the four servos, open the page and press
   Setup > Centre. Leave them powered while you fit the horns.
2. **Hip servos.** Drop one into each slot in the tub floor from above, shaft down and towards the
   back. Two servo screws each.
3. **Legs.** Press a single-arm horn into the channel on the underside of each leg plate, arm
   pointing to the middle of the robot. From below, push the leg onto the hip servo with the strut
   pointing straight back, and fit the horn screw.
4. **Foot servos.** Slide one into each foot from the back, shaft pointing back and nearer the
   middle of the robot, cable out through the window on the inner side. Two servo screws each.
5. **Ankles.** Pass the foot servo's shaft through the hole in the leg strut from the front. Press a
   horn onto it from behind, arm pointing up in its channel, and fit the horn screw.
6. **Cables.** Feed the two foot cables up through the slot at the front of the tub floor.
7. **Board.** Clip the board into its carrier, USB socket to the back, and set the carrier on the
   two rails; its ears drop into the notches. Plug in the servos.
8. **Battery (optional).** Slide it in under the deck from the front, tilted over the front edge of
   the bay, and tie it through the two holes.
9. **Trim.** Ears and tail press into their slots. Glue the eye inlays in, smaller face inward; they
   bend to the curve of the head. The dome clicks onto the tub; two M2 screws from the sides lock it.

## Calibration

On the page, under Setup:

1. Press **Toes out**. Both feet must turn outward. Press **Lean**: both soles must tip the same
   way, so that on the table the robot leans onto its left foot. Tick **Reverse** for any joint
   that moves the other way (servo brands differ).
2. Press **Centre** and use the trim buttons until the feet point straight ahead and the soles are
   flat. If a trim passes 10, refit that horn one spline tooth over instead.
3. Press **Save**.

## What was tested, and what was not

`tests/verify.py` runs 97 checks against the model and the exported STL files. All pass.

- **Meshes.** All 13 STL files are watertight, one body each, and match the model's volume.
- **Servo fit.** A nominal, the largest (23.1 x 12.6) and the smallest (22.2 x 11.8) SG90 each seat
  in the hip slots and foot tunnels with no overlap, along a clear insertion path, on at least
  94 mm2 of tab seat. Cables leave through their openings.
- **Horn sockets.** The arm can turn at most 1.2 degrees in its channel; the ankle spline is
  engaged by 3.1 mm.
- **Assembly.** No two of the 19 parts overlap. Both boards fit their carriers, a USB-C plug
  reaches the socket through the door, a 25 x 35 x 10 mm battery slides into its bay.
- **Leg motion.** Hips +/-30 degrees and ankles +/-25 degrees clear the body by 1.3 mm or more.
  7,480 combinations of both legs inside the firmware's limits were swept: no collisions.
  The firmware's limiter held for 200,000 random poses, and every pose of all eight moves,
  taken from the firmware's own code, is collision-free.
- **Balance and walking.** Standing, the centre of mass is 25 mm inside the footprint. Through
  a walking stride it stays at least 4.6 mm inside the sole of the standing foot while the
  other foot is 10 mm or more off the ground, and each stride moves the robot 35 mm forward.
  Leaning needs about a fifth of an SG90's torque.
- **Printing.** PrusaSlicer 2.9 slices every part without errors, and its automatic supports
  (anything flatter than 40 degrees) add 0.0 g to every part.
- **Firmware.** Compiles for both boards (sizes in `docs/evidence/firmware_build.json`).

Not tested, because it needs the real thing:

- **Nothing has been printed yet.** Fits are checked against published SG90 dimensions and their
  tolerance range. Horn shapes vary by brand; that is what the fit coupon is for.
- **Walking is checked by geometry and statics, not dynamics.** Servo lag, backlash, friction and
  floor grip are not modelled. Expect to tune `GAIT_LEAN_DEG` and `GAIT_STEP_DEG` in
  `firmware/include/gait.h`, or the speed slider, on the real robot.
- **The firmware has not run on a board.** It compiles; Wi-Fi, touch and buzzer are untried.

## Rebuild

```bash
uv venv --python 3.12 .venv && uv pip install -p .venv manifold3d trimesh numpy shapely pyvista
.venv/bin/python cad/build.py          # writes stl/
.venv/bin/python tools/slice.py        # slices every part (needs Docker and tools/Dockerfile.slicer)
.venv/bin/python tools/firmware_check.py
.venv/bin/python tests/verify.py       # writes docs/test_report.md
.venv/bin/python cad/render.py         # writes docs/img/
```

The slicer image is built once with `docker build -t ottomon-slicer -f tools/Dockerfile.slicer tools`.

## Layout

- `cad/` - the model, the STL export and the renders
- `stl/` - printable files
- `firmware/` - PlatformIO project; `include/gait.h` and `include/limits.h` are shared with the tests
- `tests/verify.py` - the test bench
- `tools/` - slicing and firmware build checks
- `docs/` - test report, evidence records, pictures
