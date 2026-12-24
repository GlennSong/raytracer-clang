#!/usr/bin/env python3
"""THE REALISM PASS'S FIXED SHOTS (#187 step 0): the island from the poses that match the reference stills (Glenn's
four, from the North Atlantic islands video), each at its own hour, so every change to the water, the light, the ground
or the clouds is judged side by side with the same views. Each pose names its height ABOVE THE GROUND under it, so a
re-plan that moves the ground keeps the view.

  python3 tools/ref_shots.py LEVEL OUT [--only NAME,...] [--env K=V ...]

OUT/<name>.png for every pose; --env sets an RT_* switch for an A/B (RT_CLOUD_HISTORY=0).

TWO MACHINES SIDE BY SIDE (Vulkan against Metal): ci_town has views of its own, each for something the parity table
(docs/renderer-parity.md) still wants looked at. Take them on both, bring one folder over, and lay them out as a page:

  python3 tools/ref_shots.py ci_town shots_vulkan          # on one machine
  python3 tools/ref_shots.py ci_town shots_metal           # on the other, from the same commit
  python3 tools/ref_shots.py --compare shots_vulkan shots_metal page.html
"""
import argparse, base64, html, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rtctl
from rtctl import send
from walk_probe import eye_at

# name: (x, z, metres above the ground, pitch, yaw, hour) -- the reference each mirrors in the comment
POSES = {
    "beach_curve": (1460, 6620, 90, -14, 25, 17.2),    # black-sand beach curving away, surf along it, from above the sea
    "heath_slope": (-560, 5600, 3, -10, 20, 17.6),     # a low eye on a hillside, the heath down to the coast and the sea
    "coast_aerial": (600, 6500, 420, -88, 30, 16.4),   # straight down on the coast: the shallows, the surf, the forest
    "forest_lake": (4085, 1770, 4, -3, 90, 11.0),      # a lake at eye level, the shore's trees in it (the lake at 4300, 1770)
}

# ci_town's: (what to look at, the commands that set the view up, seconds to settle). The town's clock is stopped once it
# has loaded, so both machines draw nearly the same moment; the last two need it running.
TOWN = {
    "noon_street": ("the asphalt, the walls, the sun's shadow", ["daynight 13", "camera 75 5 118 -12 20"], 14),   # (first: the grass is still growing)
    "noon_towers": ("glass by day, corners and contacts", ["daynight 13", "camera 60 4 200 4 0"], 6),
    "noon_occlusion": ("ambient occlusion alone", ["daynight 13", "camera 60 4 200 4 0", "view 1"], 6),
    "river_bank": ("the river, its foam, the blue-grey blocks by the bank", ["daynight 13", "camera 30 20 235 -30 0"], 6),
    "far_wood": ("far trees, clouds", ["daynight 13", "camera -480 12 -500 0 -90"], 6),
    "near_wood": ("the same trees nearer than their far form", ["daynight 13", "camera -560 12 -500 0 -90"], 6),
    "dusk_towers": ("the low sun, glass", ["daynight 18.5", "camera 60 4 200 4 0"], 6),
    "night_street": ("the lamps' light and shadows, bloom", ["daynight 21", "camera 75 5 118 -12 20"], 8),
    "night_lamp_shadows": ("the lamps' shadows alone", ["daynight 21", "camera 75 5 118 -12 20", "view 21"], 8),
    "night_windows": ("lit rooms, their bands of two or three", ["daynight 22", "camera 60 40 200 4 0"], 8),
    "night_sky": ("stars, the city's glow", ["daynight 22", "camera -480 12 -500 25 -90"], 8),
    # (the last two run the clock: a building's rooms grow round the player, and the rain comes with the weather's steps)
    "rain_noon": ("falling rain, the wet road, puddles", ["sim resume", "daynight 13", "camera 75 5 118 -12 20", "wet off", "rain 30"], 20),
    "office_night": ("the room in its own windows, soft shadows on the ceiling",
                     ["rain off", "daynight 21", "sim resume", "teleport 50 19 50 0 180"], 14),
}


def take_town(sock, out, want):
    # the weather settles on a worker (3 to 45 s) as the level starts, in whatever that day has, and again when it is set
    # by hand: until then the clouds are not the weather's, and no rain can fall
    def settled(words):
        for _ in range(360):
            if words in open(os.path.join(out, "viewer.log"), "rb").read(): return
            time.sleep(0.5)
        print("the weather did not settle in 180 s: the clouds may differ, and it may not rain", flush=True)
    settled(b"[weather] settled in")
    send(sock, "weather fair now")
    settled(b"[weather] settled afresh")
    send(sock, "wet 0")   # (dry ground, whatever fell before)
    time.sleep(3)
    send(sock, "sim pause")
    for name in want:
        _, steps, settle = TOWN[name]
        send(sock, "view 0")
        for c in steps:
            reply = send(sock, c)
            if not reply.startswith("ok"): sys.exit(f"{name}: {c}: {reply}")
        time.sleep(settle)
        path = os.path.join(out, name + ".png")
        if os.path.exists(path): os.remove(path)
        send(sock, f"shot {path}")
        for _ in range(100):   # (the picture is written a frame or two later)
            if os.path.exists(path): break
            time.sleep(0.1)
        time.sleep(0.5)
        print(name, "ok" if os.path.exists(path) else "NO PICTURE", flush=True)


def compare(a, b, page):
    """Both folders' pictures in one page that needs nothing beside it."""
    def picture(folder, name):
        path = os.path.join(folder, name + ".png")
        if not os.path.exists(path): return "<p>no picture</p>"
        return f'<img src="data:image/png;base64,{base64.b64encode(open(path, "rb").read()).decode()}">'
    names = sorted({f[:-4] for d in (a, b) for f in os.listdir(d) if f.endswith(".png")})
    order = [n for n in TOWN if n in names] + [n for n in names if n not in TOWN]
    left, right = (html.escape(os.path.basename(os.path.abspath(d))) for d in (a, b))
    rows = "".join(f"<h2>{html.escape(n)}</h2><p>{html.escape(TOWN[n][0]) if n in TOWN else ''}</p>"
                   f"<div><figure>{picture(a, n)}<figcaption>{left}</figcaption></figure>"
                   f"<figure>{picture(b, n)}<figcaption>{right}</figcaption></figure></div>" for n in order)
    with open(page, "w") as f:
        f.write("<!doctype html><meta charset=utf-8><title>Side by side</title><style>body{background:#181818;color:#ddd;"
                "font:15px system-ui;margin:20px}div{display:flex;gap:8px}figure{margin:0;flex:1}img{width:100%}"
                "h2{margin:28px 0 0}p{margin:4px 0 8px;color:#aaa}</style>" + rows)
    print(f"{page}: {len(order)} views")


def main():
    if sys.argv[1:2] == ["--compare"]:
        if len(sys.argv) != 5: sys.exit("usage: ref_shots.py --compare FOLDER FOLDER page.html")
        return compare(*sys.argv[2:])
    ap = argparse.ArgumentParser()
    ap.add_argument("level")
    ap.add_argument("out")
    ap.add_argument("--only", default="")
    ap.add_argument("--env", nargs="*", default=[])
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    env = dict(os.environ, RT_VSYNC="0", RT_PROBE_TAG="ref_shots", RT_AUDIO="null", RT_HIDE_UI="1")
    for kv in a.env:
        k, v = kv.split("=", 1)
        env[k] = v
    town = os.path.splitext(os.path.basename(a.level))[0] == "ci_town"
    poses = TOWN if town else POSES
    want = [n for n in a.only.split(",") if n] or list(poses)
    if set(want) - set(poses): sys.exit(f"no such view: {', '.join(set(want) - set(poses))} (there are {', '.join(poses)})")
    proc, sock = rtctl.launch("build-viewer/viewer", a.level, log=open(os.path.join(out, "viewer.log"), "wb"), env=env)
    try:
        send(sock, "info", timeout=2400)
        send(sock, "overlay hud off")
        send(sock, "overlay ui off")
        send(sock, "overlay debug off")
        if town:
            take_town(sock, out, want)
            return
        for name in want:
            x, z, up, pitch, yaw, hour = POSES[name]
            send(sock, f"daynight {hour}")
            g = eye_at(sock, x, z)
            g = (g - 1.6) if g is not None else 0.0   # (the eye: the ground is under it)
            send(sock, f"camera {x} {g + up:.1f} {z} {pitch} {yaw}")
            time.sleep(10)
            print(name, send(sock, f"shot {os.path.join(out, name + '.png')}"), flush=True)
            time.sleep(2)
    finally:
        try: send(sock, "quit", timeout=5)
        except Exception: pass
        time.sleep(3)
        if proc.poll() is None: proc.terminate()


if __name__ == "__main__":
    main()
