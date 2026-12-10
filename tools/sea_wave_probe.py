#!/usr/bin/env python3
"""sea_wave_probe.py: does the sea a swimmer rides stand where the sea is drawn? (ADR-0632)

The CPU's sea height (UnderwaterSystem::surfaceAt -> seaSurfaceWaveAt) and the GPU's (mesh.vert lifting the sea's
rings) run the same wave text (shaders/vulkan/sea_waves.glsl). This checks the two agree in a running viewer: in a
storm, with the sim paused (the wave clock still), the camera 8 m over the open sea (above a storm crest) looking straight down,
`sea?` answers the CPU's height under the camera and the one the last frame drew at the screen's centre.

    tools/sea_wave_probe.py [--viewer build-viewer/viewer] [--level assets/levels/island_8_nature.json] [--tol 0.03]

Exit 0 when every point agrees within --tol metres. Needs a GPU (run it where the viewer can).
"""
import argparse
import os
import re
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__))))
import rtctl  # noqa: E402

# open water off the island's windward coast, and in its lee (x, z)
POINTS = [(-6400.0, 2950.0), (-6900.0, 3300.0), (6600.0, -3100.0), (-1000.0, -6800.0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--viewer", default="build-viewer/viewer")
    ap.add_argument("--level", default="assets/levels/island_8_nature.json")
    ap.add_argument("--tol", type=float, default=0.03)
    ap.add_argument("--log", default=None)
    a = ap.parse_args()
    log = open(a.log, "wb") if a.log else None
    proc, sock = rtctl.launch(a.viewer, a.level, log=log)
    bad = 0
    try:
        rtctl.send(sock, "camera?", timeout=1800)   # the first answer waits out the load
        rtctl.send(sock, "weather storm now")
        time.sleep(30)                               # the state map bakes for the new wind
        for x, z in POINTS:
            rtctl.send(sock, "sim resume")
            rtctl.send(sock, "camera %.1f 8.0 %.1f -89.9 0" % (x, z))
            time.sleep(4)
            rtctl.send(sock, "sim pause")            # the wave clock stands still
            time.sleep(2)                            # (the occlusion depth is a few frames old)
            ans = rtctl.send(sock, "sea?")
            m = re.search(r"cpu=(-?[\d.]+) drawn=(-?[\d.na]+)", ans)
            if not m or "nan" in m.group(2):
                print("NO ANSWER", x, z, ans)
                bad += 1
                continue
            cpu, drawn = float(m.group(1)), float(m.group(2))
            ok = abs(cpu - drawn) <= a.tol and "state in" in ans
            bad += 0 if ok else 1
            print("%s %8.1f %8.1f cpu %.3f drawn %.3f (%s)" % ("ok  " if ok else "FAIL", x, z, cpu, drawn, ans))
    finally:
        rtctl.stop(proc)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
