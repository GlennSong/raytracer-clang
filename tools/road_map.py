#!/usr/bin/env python3
"""ROAD MAP: a browser page of a level's lane graph and its faults, from `lanes_tool lanegraph` output.

    build-viewer/lanes_tool lanegraph <graph.json> --out DIR      (writes lane_graph.svg, reach.txt, corner_faults.txt,
                                                                   model_problems.txt)
    python3 tools/road_map.py DIR [--out OUTDIR] [--name NAME]

Writes OUTDIR/index.html and OUTDIR/road_map.json (OUTDIR defaults to DIR/road_map). Open index.html through any static
server (`python3 -m http.server -d OUTDIR`), since the page fetches its JSON beside it.

What the map shows:
  - every lane, coloured by whether a car can reach it and get back (reach.txt: the largest part, or the reason a lane
    is outside it);
  - every junction outline, labelled with its id (j<N>, the ids corner_faults.txt and model_problems.txt use);
  - the turns closed to cars (corner faults), at the point the check failed, by kind: leaves the paved road, or a
    bend tighter than the car turns in;
  - junctions where an arriving lane takes no turn at all (model_problems.txt "takes no turn"), e.g. an off-ramp.

Coordinates: the page draws in the SVG's own frame (y down) and reports plan points (x, y), as the engine's tools do.
"""
import argparse
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def rdp(pts, tol):
    """Ramer-Douglas-Peucker on a list of (x, y)."""
    if len(pts) < 3:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        ax, ay = pts[a]
        bx, by = pts[b]
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy) or 1e-9
        best, bi = -1.0, -1
        for i in range(a + 1, b):
            px, py = pts[i]
            d = abs(dy * (px - ax) - dx * (py - ay)) / L
            if d > best:
                best, bi = d, i
        if best > tol:
            keep[bi] = True
            stack.append((a, bi))
            stack.append((bi, b))
    return [p for p, k in zip(pts, keep) if k]


def group(svg, gid):
    m = re.search(r"<g id='%s'[^>]*>(.*?)</g>" % re.escape(gid), svg, re.S)
    return m.group(1) if m else ""


def pointsOf(s):
    out = []
    for pair in s.split():
        x, y = pair.split(",")
        out.append((float(x), float(y)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--out")
    ap.add_argument("--name", default="")
    ap.add_argument("--tolerance", type=float, default=0.4, help="metres a simplified lane may stray from its line")
    ap.add_argument("--geometry", help="an earlier road_map.json to take the lanes and junctions from, when DIR has no "
                                       "lane_graph.svg (the lanes and junctions must be the same: only turns changed)")
    a = ap.parse_args()
    D = a.dir
    out = a.out or os.path.join(D, "road_map")
    os.makedirs(out, exist_ok=True)

    prior = None
    if os.path.exists(os.path.join(D, "lane_graph.svg")):
        svg = open(os.path.join(D, "lane_graph.svg")).read()
        t = re.search(r"drawn at \(x - (-?[\d.]+), (-?[\d.]+) - y\)", svg)
        ox, oy = float(t.group(1)), float(t.group(2))
        # LANES, in lane id order
        lanes = [pointsOf(m) for m in re.findall(r"<polyline[^>]*points='([^']*)'", group(svg, "lanes"))]
    elif a.geometry:
        prior = json.load(open(a.geometry))
        ox, oy = prior["origin"]
        lanes = [None] * prior["laneCount"]
        for lst in prior["lanes"].values():
            for lane in lst:
                lanes[lane[0]] = [(lane[k] / 10, lane[k + 1] / 10) for k in range(1, len(lane), 2)]
    else:
        sys.exit("no lane_graph.svg in %s (pass --geometry an earlier road_map.json)" % D)
    toSvg = lambda x, y: (x - ox, oy - y)

    # REACH: the reason each lane outside the largest part is outside it
    cats = {}           # category key -> label
    catOf = [0] * len(lanes)
    cats[0] = "In the largest part a car can get round"
    summary = []
    for line in open(os.path.join(D, "reach.txt")):
        line = line.rstrip("\n")
        m = re.match(r"(\d+) lanes (cannot get back|cannot be reached): (.*?): ([\d ]+)$", line)
        if m:
            key = len(cats)
            cats[key] = "%s: %s" % (m.group(2).capitalize(), m.group(3))
            for i in m.group(4).split():
                i = int(i)
                if i < len(catOf):
                    catOf[i] = key
        elif line.startswith("largest part"):
            summary.append(line)

    lanesByCat = {}
    for i, pts in enumerate(lanes):
        s = pts if prior else rdp(pts, a.tolerance)
        flat = []
        for x, y in s:
            flat += [round(x * 10), round(y * 10)]
        lanesByCat.setdefault(catOf[i], []).append([i] + flat)

    # JUNCTIONS
    junctions = list(prior["junctions"]) if prior else []
    jg = "" if prior else group(svg, "junctions")
    for poly, tx, ty, label in re.findall(
            r"<polygon points='([^']*)'/>\s*<text x='([\d.-]+)' y='([\d.-]+)'[^>]*>J(\d+)</text>", jg):
        pts = pointsOf(poly)
        flat = []
        for x, y in pts:
            flat += [round(x * 10), round(y * 10)]
        junctions.append({"id": int(label), "c": [round(float(tx) * 10), round(float(ty) * 10)], "p": flat})
    jById = {j["id"]: j for j in junctions}

    # CORNER FAULTS closed to cars
    faults = []
    lvFaults = 0
    for line in open(os.path.join(D, "corner_faults.txt")):
        m = re.match(r"j(\d+) arm (\d+) -> (\d+) (\S+) (\S+) -> (\S+): (.*)$", line.strip())
        if not m:
            continue
        rest = m.group(7)
        car = re.search(r"\[car: ([^\]]*)\]", rest)
        if "[long_vehicle:" in rest:
            lvFaults += 1
        if not car:
            continue
        why = car.group(1)
        at = re.search(r"\((-?[\d.]+), (-?[\d.]+)\)", why)
        x, y = (float(at.group(1)), float(at.group(2))) if at else (None, None)
        if x is None:
            j = jById.get(int(m.group(1)))
            sx, sy = (j["c"][0] / 10, j["c"][1] / 10) if j else (0, 0)
        else:
            sx, sy = toSvg(x, y)
        kind = "offroad" if "leaves the paved road" in why else ("tight" if "tightest bend" in why else "other")
        faults.append({"j": int(m.group(1)), "arms": "%s → %s" % (m.group(2), m.group(3)), "turn": m.group(4).replace("_", " "),
                       "from": m.group(5), "to": m.group(6), "kind": kind, "why": why,
                       "at": [round(sx * 10), round(sy * 10)]})

    # JUNCTIONS WHERE AN ARRIVING LANE TAKES NO TURN
    noTurn = []
    mp = os.path.join(D, "model_problems.txt")
    if os.path.exists(mp):
        for line in open(mp):
            m = re.match(r"junction j(\d+): arm (\d+): arriving lane (\S+) \(kind (\S+), slot \d+\) takes no turn: (.*)$", line.strip())
            if m and int(m.group(1)) in jById:
                j = jById[int(m.group(1))]
                noTurn.append({"j": int(m.group(1)), "arm": int(m.group(2)), "lane": m.group(3), "kind": m.group(4),
                               "why": m.group(5), "at": j["c"]})

    # BOUNDS
    xs = [v for pts in lanes for v, _ in pts]
    ys = [v for pts in lanes for _, v in pts]
    data = {
        "name": a.name or os.path.basename(os.path.normpath(D)),
        "origin": [ox, oy],
        "bounds": [min(xs), min(ys), max(xs), max(ys)],
        "laneCount": len(lanes),
        "summary": summary,
        "cats": {str(k): v for k, v in cats.items()},
        "catCounts": {str(k): sum(1 for c in catOf if c == k) for k in cats},
        "lanes": {str(k): v for k, v in lanesByCat.items()},
        "junctions": junctions,
        "faults": faults,
        "longVehicleFaults": lvFaults,
        "noTurn": noTurn,
    }
    with open(os.path.join(out, "road_map.json"), "w") as f:
        json.dump(data, f, separators=(",", ":"))
    page = open(os.path.join(HERE, "road_map.html")).read()
    with open(os.path.join(out, "index.html"), "w") as f:
        f.write(page)
    size = os.path.getsize(os.path.join(out, "road_map.json"))
    print("wrote %s (%d lanes, %d junctions, %d car corner faults, %d no-turn lanes; json %.1f MB)" % (
        out, len(lanes), len(junctions), len(faults), len(noTurn), size / 1e6))


if __name__ == "__main__":
    sys.exit(main())
