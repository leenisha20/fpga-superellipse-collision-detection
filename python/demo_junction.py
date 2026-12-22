import math, os, shutil, subprocess, sys
home = os.environ.get("SUMO_HOME") or os.path.dirname(os.path.dirname(shutil.which("sumo")))
sys.path.append(os.path.join(home, "tools"))
import traci

# live link to the Verilog superellipse check
oss = os.path.join(os.path.expanduser("~"), "oss-cad-suite")
os.environ["PATH"] = os.pathsep.join([os.path.join(oss, "bin"), os.path.join(oss, "lib"), os.environ["PATH"]])
subprocess.run([shutil.which("iverilog"), "-o", "results/live.out", "rtl/superellipse.v",
                "rtl/collision_check.v", "tb/tb_live.v"], check=True)
verilog = subprocess.Popen([shutil.which("vvp"), "results/live.out"], stdin=subprocess.PIPE,
                           stdout=subprocess.PIPE, text=True)

MODE = "baseline" if "baseline" in sys.argv else "laneless"
LF = LR = 1.4
WB = LF + LR
T = 1.0
COLOURS = [(0, 180, 0), (255, 170, 0), (255, 0, 0)]
NAMES = ["SAFE", "WARNING", "DANGER"]

def ask(dx, dy, dxp, dyp, v):
    print(*(round(n * 10) for n in (dx, dy, dxp, dyp, 10 + v)), file=verilog.stdin, flush=True)
    return int(verilog.stdout.readline())

def ask_many(qs):
    """Send many checks to the Verilog at once."""
    if not qs:
        return []
    verilog.stdin.write("".join(" ".join(str(round(n * 10)) for n in (a, b, c, d, 10 + v)) + "\n"
                                for a, b, c, d, v in qs))
    verilog.stdin.flush()
    return [int(verilog.stdout.readline()) for _ in qs]

def bicycle(v, delta, dt=0.1):
    x = y = yaw = 0.0
    beta = math.atan(LR / WB * math.tan(delta))
    for _ in range(round(T / dt)):
        x += v * math.cos(yaw + beta) * dt
        y += v * math.sin(yaw + beta) * dt
        yaw += v / LR * math.sin(beta) * dt
    return x, y, yaw

def chaikin(pts, n):
    for _ in range(n):
        new = [pts[0]]
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            new += [(0.75*x0 + 0.25*x1, 0.75*y0 + 0.25*y1), (0.25*x0 + 0.75*x1, 0.25*y0 + 0.75*y1)]
        new.append(pts[-1])
        pts = new
    return pts

def resample(pts, ds):
    cum = [0.0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.hypot(x1 - x0, y1 - y0))
    out, j, s = [], 0, 0.0
    while s <= cum[-1]:
        while j < len(cum) - 2 and cum[j + 1] < s:
            j += 1
        seg = cum[j + 1] - cum[j]
        f = 0.0 if seg == 0 else (s - cum[j]) / seg
        out.append((pts[j][0] + f * (pts[j + 1][0] - pts[j][0]), pts[j][1] + f * (pts[j + 1][1] - pts[j][1])))
        s += ds
    return out

def rect(cx, cy, h, L, W):
    c, s = math.cos(h), math.sin(h)
    return [(cx + a*c - b*s, cy + a*s + b*c) for a, b in ((L/2, W/2), (L/2, -W/2), (-L/2, -W/2), (-L/2, W/2))]

def overlap(p, q):
    for poly in (p, q):
        for i in range(4):
            ax, ay = poly[i-1][1] - poly[i][1], poly[i][0] - poly[i-1][0]
            pa = [ax*x + ay*y for x, y in p]
            pb = [ax*x + ay*y for x, y in q]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True

def region_pts(cx, cy, yaw, v):
    a, b = 10 + v, 2.5
    pts = []
    for i in range(73):
        c, s = math.cos(math.radians(i*5)), math.sin(math.radians(i*5))
        px = a * math.copysign(abs(c) ** 0.5, c)
        py = b * math.copysign(abs(s) ** 0.5, s)
        pts.append((cx + px*math.cos(yaw) - py*math.sin(yaw), cy + px*math.sin(yaw) + py*math.cos(yaw)))
    return pts

traci.start(["sumo-gui", "-c", "sumo/junction.sumocfg", "--delay", "40",
             "--collision.action", "warn", "--no-warnings"])

# where the network really is (handles any coordinate shift)
sx, sy = traci.lane.getShape("w_in_0")[0]
OX, OY = sx + 400.0, sy
CX, CY = 500.0 + OX, OY

# reference line: road -> junction -> roundabout (enter west arm, leave east arm) -> road
coarse = [(-395.0, 0.0), (0.0, 0.0), (380.0, 0.0)]
for ang in range(165, 0, -15):
    coarse.append((500 + 45*math.cos(math.radians(ang)), 45*math.sin(math.radians(ang))))
coarse += [(620.0, 0.0), (740.0, 0.0)]
P = resample(chaikin([(a + OX, b + OY) for a, b in coarse], 3), 1.0)

NORM = []
for i in range(len(P)):
    a, b = P[max(i - 1, 0)], P[min(i + 1, len(P) - 1)]
    tx, ty = b[0] - a[0], b[1] - a[1]
    n = math.hypot(tx, ty) or 1.0
    NORM.append((-ty / n, tx / n))            # left of the direction of travel

def pursuit(px_, py_, ps_, ii, off, v):
    """Steering angle to follow the reference line shifted sideways by off metres."""
    Ld = max(6.0, v + 4.0)
    j = min(len(P) - 1, int(ii + Ld))
    tx, ty = P[j][0] + off * NORM[j][0], P[j][1] + off * NORM[j][1]
    al = math.atan2(-(tx - px_) * math.sin(ps_) + (ty - py_) * math.cos(ps_),
                    (tx - px_) * math.cos(ps_) + (ty - py_) * math.sin(ps_))
    return max(-0.35, min(0.35, math.atan2(2 * WB * math.sin(al), Ld)))

idx = 5
x, y = P[idx]
psi = math.atan2(P[idx + 1][1] - y, P[idx + 1][0] - x)
speed, delta = 8.0, 0.0

traci.polygon.add("ego_body", rect(x, y, psi, 4.5, 1.8), (0, 220, 0), fill=True, layer=12)
traci.polygon.add("region", region_pts(x, y, psi, speed), COLOURS[0], fill=False, layer=10, lineWidth=0.4)
traci.gui.setZoom("View #0", 500)

info, samples, path = {}, [], []
held, goal = set(), 0.0
ahead, passed, hit_ids = set(), set(), set()
tally = [0, 0, 0]
zsum, zcnt = {"road": 0.0, "junction": 0.0, "ring": 0.0}, {"road": 0, "junction": 0, "ring": 0}
step = hit_steps = stopped = printed = 0
max_off, min_d, finished = 0.0, 999.0, False
last_key, last_zone = None, None

while step < 9000:
    traci.simulationStep()
    step += 1
    cars = traci.vehicle.getIDList()

    # position on the reference line
    best_i, best_d = idx, 1e9
    for i in range(max(0, idx - 3), min(len(P), idx + 60)):
        d = math.hypot(P[i][0] - x, P[i][1] - y)
        if d < best_d:
            best_i, best_d = i, d
    idx = best_i
    max_off = max(max_off, best_d)
    if idx >= len(P) - 8:
        finished = True
        break

    dring = math.hypot(x - CX, y - CY)
    if dring < 90:
        zone, cruise, half = "ring", 7.0, 7.0
    elif abs(x - OX) < 40 and abs(y - OY) < 40:
        zone, cruise, half = "junction", 8.0, 10.0
    else:
        zone, cruise, half = "road", 12.0, 6.0
    if zone != last_zone:
        traci.gui.setZoom("View #0", 250 if zone != "road" else 500)
        last_zone = zone

    # every vehicle near the ego car
    others = {}
    for c in cars:
        fx, fy = traci.vehicle.getPosition(c)
        if step % 10 == 0:
            samples.append((fx, fy))
        if abs(fx - x) > 70 or abs(fy - y) > 70:
            continue
        if c not in info:
            info[c] = (traci.vehicle.getLength(c), traci.vehicle.getWidth(c))
        L, W = info[c]
        h = math.radians(90 - traci.vehicle.getAngle(c))
        others[c] = (fx - L/2*math.cos(h), fy - L/2*math.sin(h), h, L, W, traci.vehicle.getSpeed(c))

    # collision test (own rectangle overlap) and bookkeeping
    me = rect(x, y, psi, 4.5, 1.8)
    near = []
    hit_now = False
    for c, (cx, cy, h, L, W, v) in others.items():
        d = math.hypot(cx - x, cy - y)
        min_d = min(min_d, d)
        dxc = (cx - x)*math.cos(psi) + (cy - y)*math.sin(psi)
        if dxc > 0:
            ahead.add(c)
        elif dxc < -3 and c in ahead:
            passed.add(c)
        if d < 12 and overlap(me, rect(cx, cy, h, L, W)):
            hit_ids.add(c)
            hit_now = True
        if d < 45 and dxc > -8:
            near.append((d, c, cx, cy, h, L, v))
    hit_steps += hit_now
    near.sort()

    rel = []
    for d, c, cx, cy, h, L, v in near[:6]:
        pts = [(cx, cy)]
        if L > 3:                                     # test the ends of long vehicles too
            k = L / 2 - 1
            pts += [(cx + k*math.cos(h), cy + k*math.sin(h)), (cx - k*math.cos(h), cy - k*math.sin(h))]
        local = [((qx - x)*math.cos(psi) + (qy - y)*math.sin(psi),
                  -(qx - x)*math.sin(psi) + (qy - y)*math.cos(psi)) for qx, qy in pts]
        rel.append((c, local, v*math.cos(h - psi), v*math.sin(h - psi)))

    # other drivers brake for the ego car if it is in their way
    for c, (cx, cy, h, L, W, v) in others.items():
        ex_ = (x - cx) * math.cos(h) + (y - cy) * math.sin(h)
        ey_ = -(x - cx) * math.sin(h) + (y - cy) * math.cos(h)
        if -1.0 < ex_ < 6.0 + 1.2 * v + L / 2 and abs(ey_) < 1.8 + W / 2:
            gap = ex_ - (L + 4.5) / 2 - 1.0
            traci.vehicle.setSpeed(c, max(0.0, min(v, 0.6 * gap)))
            held.add(c)
        elif c in held:
            traci.vehicle.setSpeed(c, -1)
            held.discard(c)
    for c in list(held):
        if c not in others:
            if c in cars:
                traci.vehicle.setSpeed(c, -1)
            held.discard(c)

    # vehicles to check: centre and both ends of long ones, with their velocity
    veh = []
    for d, c, cx, cy, h, L, v in near[:6]:
        pts = [(cx, cy)]
        if L > 3:
            k = L / 2 - 1
            pts += [(cx + k * math.cos(h), cy + k * math.sin(h)), (cx - k * math.cos(h), cy - k * math.sin(h))]
        veh.append((pts, v * math.cos(h), v * math.sin(h)))

    vp = max(speed, 3.0)
    dstar = pursuit(x, y, psi, idx, 0.0, vp)

    def rollout(off):
        """Bicycle model: where the ego car is after 0.5, 1.0, 1.5 and 2.0 s if it steers towards the offset line."""
        px_, py_, ps_, ii, out = x, y, psi, float(idx), []
        for k in range(1, 21):
            d_ = pursuit(px_, py_, ps_, ii, off, vp)
            b_ = math.atan(LR / WB * math.tan(d_))
            px_ += vp * math.cos(ps_ + b_) * 0.1
            py_ += vp * math.sin(ps_ + b_) * 0.1
            ps_ += vp / LR * math.sin(b_) * 0.1
            ii += vp * 0.1
            if k % 5 == 0:
                out.append((k * 0.1, px_, py_, ps_))
        return out

    def conflicts_for(off):
        qs = []
        for t, px_, py_, ps_ in rollout(off):
            cs, sn = math.cos(ps_), math.sin(ps_)
            for pts, vx, vy in veh:
                for gx, gy in pts:
                    gx, gy = gx + vx * t, gy + vy * t
                    xr = (gx - px_) * cs + (gy - py_) * sn
                    yr = -(gx - px_) * sn + (gy - py_) * cs
                    if -3.0 < xr < 45.0 and abs(yr) < 8.0:
                        qs.append((xr, yr, xr, yr, vp))
        return sum(f == 2 for f in ask_many(qs))

    lim = {"road": 4.0, "junction": 4.0, "ring": 2.5}[zone]
    offs = [0.0] if MODE == "baseline" else [o for o in (-4.0, -2.5, -1.2, 0.0, 1.2, 2.5, 4.0) if abs(o) <= lim]
    best = None
    for o in offs:
        n = conflicts_for(o)
        cost = 1000 * n + 8 * abs(o) + 4 * abs(o - goal)
        if best is None or cost < best[0]:
            best = (cost, o, n)
    _, goal, conflicts = best
    want = pursuit(x, y, psi, idx, goal, vp)
    delta = max(delta - 0.1, min(delta + 0.1, want))

    # outline colour = Verilog result for "just follow the reference line"
    t1, qx, qy, qpsi = rollout(0.0)[1]
    cs, sn = math.cos(qpsi), math.sin(qpsi)
    qs = []
    for pts, vx, vy in veh:
        for gx, gy in pts:
            dx = (gx - x) * math.cos(psi) + (gy - y) * math.sin(psi)
            dy = -(gx - x) * math.sin(psi) + (gy - y) * math.cos(psi)
            xr = (gx + vx * t1 - qx) * cs + (gy + vy * t1 - qy) * sn
            yr = -(gx + vx * t1 - qx) * sn + (gy + vy * t1 - qy) * cs
            nx, ny = (dx, dy) if dx > -3 else (1000.0, 0.0)
            lx, ly = (xr, yr) if xr > -3 else (1000.0, 0.0)
            qs.append((nx, ny, lx, ly, vp))
    flag = max(ask_many(qs), default=0)
    tally[flag] += 1

    # speed
    target = min(cruise, math.sqrt(3.0 * WB / max(abs(math.tan(dstar)), 1e-3)))
    if conflicts:
        speed = max(0.0, speed - 0.4)
    elif flag >= 1 and abs(goal) < 0.5:
        speed = max(min(speed, 3.0), speed - 0.2)
    elif speed < target:
        speed = min(target, speed + 0.25)
    else:
        speed = max(target, speed - 0.4)
    zsum[zone] += speed
    zcnt[zone] += 1
    stopped += speed < 0.3
    if stopped > 400:
        print("Ego has been stopped for 40 s: giving up", flush=True)
        break

    key = (zone, flag)
    if key != last_key and printed < 40:
        print(f"t={step/10:6.1f}s  {zone:8s} outline {NAMES[flag]:7s} speed {speed:4.1f} m/s  steering {math.degrees(delta):+5.1f} deg", flush=True)
        printed += 1
    last_key = key

    # bicycle model moves the ego car
    beta = math.atan(LR / WB * math.tan(delta))
    x += speed * math.cos(psi + beta) * 0.1
    y += speed * math.sin(psi + beta) * 0.1
    psi += speed / LR * math.sin(beta) * 0.1
    path.append((x, y, flag))

    traci.polygon.setShape("ego_body", rect(x, y, psi, 4.5, 1.8))
    traci.polygon.setShape("region", region_pts(x, y, psi, speed))
    traci.polygon.setColor("region", COLOURS[flag])
    traci.gui.setOffset("View #0", x, y)

dur = max(step / 10, 0.1)
avg = lambda z: zsum[z] / zcnt[z] if zcnt[z] else 0.0
verdict = "NO COLLISION" if not hit_ids else "COLLISION with " + ", ".join(sorted(hit_ids))
summary = (f"Mode: {MODE}\n"
           f"Result: {verdict}\n"
           f"Reached the end of the route: {'yes' if finished else 'no'}\n"
           f"Distance {idx} m in {dur:.0f} s (average {idx/dur:.1f} m/s)\n"
           f"Average speed: road {avg('road'):.1f}, junction {avg('junction'):.1f}, roundabout {avg('ring'):.1f} m/s\n"
           f"Vehicles passed: {len(passed)}\n"
           f"Closest approach to any vehicle (centre to centre): {min_d:.1f} m\n"
           f"Largest sideways distance from the reference line: {max_off:.1f} m\n"
           f"Time steps safe / warning / danger: {tally[0]} / {tally[1]} / {tally[2]}\n")
print(summary)
open(f"results/junction_{MODE}.txt", "w").write(summary)

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(15, 7))
    for lid in traci.lane.getIDList():
        shp = traci.lane.getShape(lid)
        ax.plot([p[0] for p in shp], [p[1] for p in shp], c="0.75", lw=0.8)
    ax.scatter([p[0] for p in samples], [p[1] for p in samples], s=3, c="tab:blue", alpha=0.25, label="other vehicles")
    for k, col in enumerate(("green", "orange", "red")):
        pts = [p for p in path if p[2] == k]
        ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=8, c=col, label=NAMES[k].lower())
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"Ego path ({MODE}): laneless road, intersection and 6-way roundabout")
    ax.legend(loc="upper left", ncol=4, fontsize=8)
    fig.tight_layout()
    fig.savefig(f"results/junction_{MODE}.png", dpi=150)
    print(f"saved results/junction_{MODE}.png")
except ImportError:
    print("matplotlib is not installed, so no plot was saved (pip install matplotlib)")
input("Press Enter to close")
traci.close()
