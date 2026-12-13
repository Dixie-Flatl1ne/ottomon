"""Build every printable part in its print orientation and write STLs."""
import pathlib
import sys

import numpy as np
import trimesh

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import ottomon as o  # noqa: E402

OUT = pathlib.Path(__file__).resolve().parent.parent / "stl"


def to_trimesh(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts), process=False)


def bed(m):
    """Centre on the bed and drop to z = 0."""
    x0, y0, z0, x1, y1, z1 = m.bounding_box()
    return m.translate([-(x0 + x1) / 2, -(y0 + y1) / 2, -z0])


def print_parts():
    """name -> (manifold in print orientation, copies to print)"""
    flip = lambda m: m.rotate([180, 0, 0])
    side = lambda m: m.rotate([0, -90, 0])
    parts = {
        "body_tub": (o.tub(), 1),
        "body_dome": (o.dome(), 1),
        "leg_left": (flip(o.leg(1)), 1),
        "leg_right": (flip(o.leg(-1)), 1),
        "foot_left": (o.foot(1), 1),
        "foot_right": (o.foot(-1), 1),
        "ear_left": (o.ear_print(1), 1),
        "ear_right": (o.ear_print(-1), 1),
        "tail": (side(o.tail()), 1),
        "eye_inlay": (o.eye_inlay(), 2),
        "fit_coupon": (o.fit_coupon(), 1),
    }
    for b in o.BOARDS:
        parts[f"carrier_{b}"] = (o.carrier(b), 1)
    return {k: (bed(m), n) for k, (m, n) in parts.items()}


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    for name, (m, n) in print_parts().items():
        tm = to_trimesh(m)
        tm.export(OUT / f"{name}.stl")
        x0, y0, z0, x1, y1, z1 = m.bounding_box()
        print(f"{name:24s} x{n}  {x1-x0:6.1f} x {y1-y0:6.1f} x {z1-z0:6.1f} mm  vol {m.volume()/1000:6.2f} cm3  "
              f"tris {m.num_tri():6d}  status {m.status()}  pieces {len(m.decompose())}  genus {m.genus()}")
