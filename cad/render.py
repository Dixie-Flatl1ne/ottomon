"""Render the assembled robot (off-screen) for a visual check."""
import pathlib
import sys

import numpy as np
import pyvista as pv

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import ottomon as o  # noqa: E402

OUT = pathlib.Path(__file__).resolve().parent.parent / "docs" / "img"
BODY, ACCENT, DARK, SERVO, HORN, PCB = "#3fc4b4", "#ff7a5c", "#22262e", "#2f6fdd", "#f4f4f4", "#1f8a4c"
COLORS = {"tub": BODY, "dome": BODY, "ear": ACCENT, "tail": ACCENT, "leg": ACCENT, "foot": ACCENT,
          "eye": DARK, "carrier": "#bbbbbb", "board": PCB, "servo": SERVO, "horn": HORN}


def pd(m):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    return pv.PolyData(v, np.hstack([np.full((len(f), 1), 3), f]).astype(np.int64))


def color(name):
    for k, c in COLORS.items():
        if k in name:
            return c
    return "#cccccc"


def eyes():
    out = {}
    for s, n in ((1, "eye_L"), (-1, "eye_R")):
        out[n] = o.eye_inlay_placed(s)
    return out


def shot(parts, path, cam, hide=(), clip=None, size=(900, 900)):
    pl = pv.Plotter(off_screen=True, window_size=size)
    pl.set_background("white")
    for name, m in parts.items():
        if any(h in name for h in hide):
            continue
        mesh = pd(m)
        if clip is not None:
            mesh = mesh.clip(normal=clip[0], origin=clip[1])
        pl.add_mesh(mesh, color=color(name), smooth_shading=True, split_sharp_edges=True, feature_angle=35,
                    specular=0.25, ambient=0.25)
    pl.add_mesh(pv.Plane(center=(0, 0, 0), direction=(0, 0, 1), i_size=220, j_size=220), color="#eeeeee")
    pl.camera_position = cam
    pl.camera.zoom(1.0)
    pl.screenshot(str(path))
    pl.close()


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    a = o.assembly()
    a.update(eyes())
    c = (0, -2, 58)
    shot(a, OUT / "front.png", [(0, -330, 95), c, (0, 0, 1)])
    shot(a, OUT / "three_quarter.png", [(210, -250, 150), c, (0, 0, 1)])
    shot(a, OUT / "side.png", [(330, 0, 70), c, (0, 0, 1)])
    shot(a, OUT / "back.png", [(-150, 290, 120), c, (0, 0, 1)])
    shot(a, OUT / "inside.png", [(170, -260, 190), (0, 0, 45), (0, 0, 1)], hide=("dome", "ear", "eye"))
    shot(a, OUT / "section.png", [(330, -40, 80), c, (0, 0, 1)], clip=((1, 0, 0), (o.HIP_X, 0, 0)))
    shot(a, OUT / "under.png", [(120, -200, -180), (0, 0, 30), (0, 0, 1)], hide=("Plane",))
    print("rendered", sorted(p.name for p in OUT.glob("*.png")))
