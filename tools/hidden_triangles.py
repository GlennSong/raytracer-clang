"""Counts the triangles of a posed character that can never be seen from outside her. It only reads; it removes nothing.

  Measure (split it over a few Blenders: PART counts from 0):
    blender -b --factory-startup CHARACTER.blend -P tools/hidden_triangles.py -- OUT.npz PART PARTS FRAME [FRAME ...]
  Add the parts up (any Python with numpy):
    python3 tools/hidden_triangles.py sum OUT0.npz OUT1.npz ...

The file must hold one mesh on one skeleton, with the movement on it. From each polygon, at each frame, rays go out in RAYS
directions from its middle and near three of its corners. A side of it counts as seen when any ray gets away without meeting
the body. A polygon is hidden only if neither side was ever seen.

What it cannot tell: a pose that was not among the frames, and a gap narrower than the spacing of the rays. So its answer is
the MOST that could go, and a game version keeps a margin around whatever was seen. A wall that wrongly pokes out through
another (the inside of Catherine's boot tops) counts as seen.
"""
import sys

import numpy as np

RAYS = 40            # directions from each point
REACH = 3.0          # how far a ray looks for the body, in the file's units: more than her height
LIFT = 2e-5          # how far off the surface a ray starts, so that it does not meet its own polygon
GRAZING = 0.05       # rays flatter to the surface than this say nothing about which side is seen
CORNER = 0.8         # how far from the middle towards a corner the other rays start


def measure(out, part, parts, frames):
    import bpy
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree
    scene = bpy.context.scene
    meshes = [o for o in scene.objects if o.type == 'MESH']
    if len(meshes) != 1:
        raise SystemExit(f"expected one mesh, found {[o.name for o in meshes]}")
    body = meshes[0]
    front = np.zeros(len(body.data.polygons), bool)
    back = np.zeros(len(body.data.polygons), bool)
    mine = frames[part::parts]
    for frame in mine:
        rng = np.random.default_rng(frame)
        ways = rng.normal(size=(RAYS, 3))
        ways = [Vector(w) for w in ways / np.linalg.norm(ways, axis=1)[:, None]]
        scene.frame_set(frame)
        posed = body.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        points = [v.co.copy() for v in posed.vertices]
        tree = BVHTree.FromPolygons(points, [tuple(p.vertices) for p in posed.polygons])
        for i, p in enumerate(posed.polygons):
            if front[i] and back[i]:
                continue
            normal, middle = p.normal, p.center
            starts = [middle] + [middle.lerp(points[v], CORNER) for v in p.vertices[:3]]
            for way in ways:
                facing = normal.dot(way)
                seen = front if facing > 0 else back
                if abs(facing) < GRAZING or seen[i]:
                    continue
                lift = normal * (LIFT if facing > 0 else -LIFT)
                seen[i] = any(tree.ray_cast(s + lift, way, REACH)[0] is None for s in starts)
        print(f"frame {frame} done", flush=True)
    np.savez(out, front=front, back=back, frames=np.array(mine),
             triangles=np.array([len(p.vertices) - 2 for p in body.data.polygons]),
             material=np.array([p.material_index for p in body.data.polygons]),
             names=np.array([m.name for m in body.data.materials]))
    print(f"WROTE {out}: {len(mine)} frames")


def total(files):
    parts = [np.load(f) for f in files]
    front = np.any([p['front'] for p in parts], 0)
    back = np.any([p['back'] for p in parts], 0)
    triangles, material = parts[0]['triangles'], parts[0]['material']
    print("frames:", sorted(int(f) for p in parts for f in p['frames']))
    print(f"{'material':22}{'triangles':>10}{'hidden':>9}{'back only':>11}")
    rows = [(str(n), material == i) for i, n in enumerate(parts[0]['names'])] + [("all", material >= 0)]
    for name, those in rows:
        if those.any():
            print(f"{name:22}{triangles[those].sum():10}{triangles[those & ~front & ~back].sum():9}"
                  f"{triangles[those & ~front & back].sum():11}")


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "sum":
        total(sys.argv[2:])
    else:
        args = sys.argv[sys.argv.index("--") + 1:]
        measure(args[0], int(args[1]), int(args[2]), [int(f) for f in args[3:]])
