"""Slice every STL with PrusaSlicer (in a container) and record what it takes to print.

Each part is sliced twice: without supports (how it is meant to be printed) and with
automatic supports for anything flatter than 40 degrees from the bed. The second run
only measures how much support the slicer would add; near zero means none is needed.
"""
import hashlib
import json
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
IMAGE = "ottomon-slicer"


def run(stl, out, extra=()):
    cmd = ["docker", "run", "--rm", "-v", f"{ROOT}:/work", IMAGE, "--export-gcode",
           "--load", "/work/tools/print_profile.ini", *extra,
           "--output", f"/work/{out.relative_to(ROOT)}", f"/work/{stl.relative_to(ROOT)}"]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    text = out.read_text(errors="ignore") if out.exists() else ""

    def grab(pat):
        m = re.search(pat, text)
        return m.group(1).strip() if m else None
    return {
        "ok": p.returncode == 0 and bool(text),
        "mm": float(grab(r"; filament used \[mm\] = ([\d.]+)") or 0),
        "grams": float(grab(r"; filament used \[g\] = ([\d.]+)") or 0),
        "time": grab(r"; estimated printing time \(normal mode\) = (.+)"),
        "layers": len(re.findall(r"^;LAYER_CHANGE", text, re.M)),
        "messages": [l.strip() for l in (p.stdout + p.stderr).splitlines()
                     if l.strip() and not re.match(r"\s*\d+ => |Slicing result exported|Done\.", l)],
    }


def minutes(t):
    if not t:
        return 0.0
    h = re.search(r"(\d+)h", t)
    m = re.search(r"(\d+)m", t)
    s = re.search(r"(\d+)s", t)
    return (int(h.group(1)) * 60 if h else 0) + (int(m.group(1)) if m else 0) + (int(s.group(1)) / 60 if s else 0)


def main():
    gdir = ROOT / "build" / "gcode"
    gdir.mkdir(parents=True, exist_ok=True)
    path = ROOT / "docs" / "evidence" / "slice_report.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    only = sys.argv[1:]                     # optional part names; the rest of the report is kept
    report = json.loads(path.read_text()) if only and path.exists() else {}
    for stl in sorted((ROOT / "stl").glob("*.stl")):
        if only and stl.stem not in only:
            continue
        plain = run(stl, gdir / f"{stl.stem}.gcode")
        sup = run(stl, gdir / f"{stl.stem}.supported.gcode",
                  ("--support-material", "--support-material-auto", "--support-material-threshold", "40"))
        (gdir / f"{stl.stem}.supported.gcode").unlink(missing_ok=True)
        report[stl.stem] = {
            "ok": plain["ok"], "grams": plain["grams"], "minutes": round(minutes(plain["time"]), 1),
            "layers": plain["layers"], "messages": plain["messages"],
            "support_grams": round(max(sup["grams"] - plain["grams"], 0.0), 2) if sup["ok"] else None,
            "sha256": hashlib.sha256(stl.read_bytes()).hexdigest(),
        }
        r = report[stl.stem]
        print(f"{stl.stem:24s} ok={r['ok']} {r['grams']:6.2f} g {r['minutes']:6.1f} min {r['layers']:4d} layers "
              f"supports would add {r['support_grams']} g  {r['messages'][:2]}")
    path.write_text(json.dumps(report, indent=1))
    sys.exit(0 if all(r["ok"] for r in report.values()) else 1)


if __name__ == "__main__":
    main()
