"""Compile the firmware for both supported boards and record the result.

Needs PlatformIO; it is run through `uvx platformio` so nothing has to be installed first.
Writes docs/evidence/firmware_build.json, which tests/verify.py checks against the sources.
"""
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))
ENVS = ["xiao_esp32s3", "esp32s3_zero"]


def main():
    from verify import firmware_hash
    pio = ["pio"] if shutil.which("pio") else ["uvx", "platformio"]
    env = dict(os.environ, PLATFORMIO_SETTING_ENABLE_TELEMETRY="no", PLATFORMIO_BUILD_DIR=str(ROOT / "build" / "pio"))
    cmd = [*pio, "run", "-d", str(ROOT / "firmware")]
    for e in ENVS:
        cmd += ["-e", e]
    p = subprocess.run(cmd, capture_output=True, text=True, env=env)
    text = p.stdout + p.stderr
    (ROOT / "build").mkdir(exist_ok=True)
    (ROOT / "build" / "pio.log").write_text(text)
    report = {"source_sha256": firmware_hash(), "envs": {}}
    m = re.search(r"PLATFORM: (.+)", text)
    report["platform"] = m.group(1).split(" > ")[0].strip() if m else "?"
    m = re.search(r"framework-arduinoespressif32 @ (\S+)", text)
    report["arduino_core"] = m.group(1) if m else "?"
    for e in ENVS:
        part = text.split(f"Processing {e} ")[-1].split("Processing ")[0] if f"Processing {e} " in text else ""
        ram = re.search(r"RAM:\s+\[.*?\]\s+([\d.]+)% \(used (\d+) bytes", part)
        flash = re.search(r"Flash:\s+\[.*?\]\s+([\d.]+)% \(used (\d+) bytes", part)
        ok = bool(re.search(rf"^{e}\s+SUCCESS", text, re.M) or "[SUCCESS]" in part) and bool(ram and flash)
        report["envs"][e] = {
            "ok": ok,
            "ram_pct": float(ram.group(1)) if ram else None, "ram_bytes": int(ram.group(2)) if ram else None,
            "flash_pct": float(flash.group(1)) if flash else None, "flash_bytes": int(flash.group(2)) if flash else None,
            "warnings": len(re.findall(r"warning:", part)),
        }
        print(e, report["envs"][e])
    out = ROOT / "docs" / "evidence" / "firmware_build.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=1))
    ok = all(v["ok"] for v in report["envs"].values())
    if not ok:
        print(text[-3000:])
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
