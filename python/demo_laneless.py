import csv, math, os, shutil, sys
home = os.environ.get("SUMO_HOME") or os.path.dirname(os.path.dirname(shutil.which("sumo")))
sys.path.append(os.path.join(home, "tools"))
import traci

import subprocess
oss = os.path.join(os.path.expanduser("~"), "oss-cad-suite")
os.environ["PATH"] = os.pathsep.join([os.path.join(oss, "bin"), os.path.join(oss, "lib"), os.environ["PATH"]])
subprocess.run([shutil.which("iverilog"), "-o", "results/live.out", "rtl/superellipse.v", "rtl/collision_check.v", "tb/tb_live.v"], check=True)
verilog = subprocess.Popen([shutil.which("vvp"), "results/live.out"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

LF, LR = 1.4, 1.4
prev = {}

def bicycle(v, delta):
    x = y = yaw = 0.0
    beta = math.atan(LR / (LF + LR) * math.tan(delta))
    for _ in range(10):
        x += v * math.cos(yaw + beta) * 0.1
        y += v * math.sin(yaw + beta) * 0.1
        yaw += v / LR * math.sin(beta) * 0.1
    return x, y

def centre(c):
    x, y = traci.vehicle.getPosition(c)
    h = math.radians(90 - traci.vehicle.getAngle(c))
    return x - 2.25*math.cos(h), y - 2.25*math.sin(h), h

def check(cars):
    ex, ey, h = centre("ego")
    v, worst = traci.vehicle.getSpeed("ego"), 0
    for c in cars:
        if c == "ego":
            continue
        x, y, _ = centre(c)
        dx = (x-ex)*math.cos(h) + (y-ey)*math.sin(h)
        dy = -(x-ex)*math.sin(h) + (y-ey)*math.cos(h)
        other_v, delta = v, 0.0
        if c in prev:
            dx0, h0 = prev[c]
            other_v = v + (dx - dx0) / 0.1
            if v > 0.1:
                delta = math.atan((LF + LR) * (h - h0) / 0.1 / v)
        prev[c] = (dx, h)
        px, py = bicycle(v, delta)
        values = (dx, dy, dx + other_v - px, dy - py, 10 + v)
        print(*(round(n*10) for n in values), file=verilog.stdin, flush=True)
        worst = max(worst, int(verilog.stdout.readline()))
    return worst

def region(v):
    """Outline of the superellipse around the ego car."""
    x, y = traci.vehicle.getPosition(v)
    yaw = math.radians(90 - traci.vehicle.getAngle(v))
    x -= 2.25 * math.cos(yaw); y -= 2.25 * math.sin(yaw)
    a, b = 10 + traci.vehicle.getSpeed(v), 2.5
    points = []
    for i in range(73):
        c, s = math.cos(math.radians(i*5)), math.sin(math.radians(i*5))
        px = a * math.copysign(abs(c)**0.5, c)
        py = b * math.copysign(abs(s)**0.5, s)
        points.append((x + px*math.cos(yaw) - py*math.sin(yaw),
                       y + px*math.sin(yaw) + py*math.cos(yaw)))
    return points

MODE = "baseline" if "baseline" in sys.argv else "laneless"
traci.start(["sumo-gui", "-c", "sumo/open.sumocfg", "--delay", "80"])
COLOURS = [(0, 180, 0), (255, 170, 0), (255, 0, 0)]
NAMES = ["SAFE", "WARNING", "DANGER"]
CRUISE, HALF = 14.0, 5.5
CAND = [0.0] if MODE == "baseline" else [-0.08, -0.04, -0.02, 0.0, 0.02, 0.04, 0.08]
y0 = traci.lane.getShape("road_0")[0][1]
car, speed, step, hits, t0, x0, shown, last = None, 10.0, 0, 0, 0, 0.0, 0, None
tally, ahead, passed, ys, path, others = [0, 0, 0], set(), set(), [], [], []
min_d = 999.0

def ask(dx, dy, dxp, dyp, v):
    print(*(round(n * 10) for n in (dx, dy, dxp, dyp, 10 + v)), file=verilog.stdin, flush=True)
    return int(verilog.stdout.readline())

while step < 4000 and traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step += 1
    cars = traci.vehicle.getIDList()
    if "ego" not in cars:
        if car is not None:
            break
        continue
    if car is None:
        car = centre("ego")
        x0, t0 = car[0], step
        traci.vehicle.setSpeedMode("ego", 0)
        traci.vehicle.setLaneChangeMode("ego", 0)
        traci.polygon.add("region", region("ego"), COLOURS[0], fill=False, layer=10, lineWidth=0.4)
        traci.gui.trackVehicle("View #0", "ego")
        traci.gui.setZoom("View #0", 500)
    if "ego" in traci.simulation.getCollidingVehiclesIDList():
        hits += 1
    x, y, psi = car

    # vehicles near the ego car, in the ego car's own frame
    near = []
    for c in cars:
        if c == "ego":
            continue
        ox, oy, oh = centre(c)
        d = math.dist((x, y), (ox, oy))
        if step % 10 == 0:
            others.append((ox, oy))
        if d < 45:
            near.append((d, c, ox, oy, oh))
    near.sort()
    rel = []
    for d, c, ox, oy, oh in near[:8]:
        dx = (ox - x) * math.cos(psi) + (oy - y) * math.sin(psi)
        dy = -(ox - x) * math.sin(psi) + (oy - y) * math.cos(psi)
        ov = traci.vehicle.getSpeed(c)
        rel.append((c, dx, dy, ov * math.cos(oh - psi), ov * math.sin(oh - psi)))
        min_d = min(min_d, d)
        if dx > 0:
            ahead.add(c)
        elif c in ahead:
            passed.add(c)

    # try each steering angle: bicycle model predicts the future position,
    # the Verilog superellipse check says whether it is inside any safety region
    best = None
    for dl in CAND:
        px, py = bicycle(speed, dl)
        conflicts = 0
        for c, dx, dy, ovx, ovy in rel:
            dxp, dyp = dx + ovx - px, dy + ovy - py
            conflicts += ask(dxp, dyp, dxp, dyp, speed) == 2
        ye = y + px * math.sin(psi) + py * math.cos(psi)
        if abs(ye - y0) > HALF:
            conflicts += 5                       # road edge counts as an obstacle
        psi_n = psi + speed / (LF + LR) * math.tan(dl)
        cost = 1000 * conflicts + 40 * abs(psi_n) + 20 * abs(dl) + 0.5 * abs(ye - y0)
        if best is None or cost < best[0]:
            best = (cost, dl, conflicts)
    _, delta, conflicts = best

    # colour of the outline = Verilog result for going straight ahead
    sx, sy = bicycle(speed, 0.0)
    shown_flag = 0
    for c, dx, dy, ovx, ovy in rel:
        shown_flag = max(shown_flag, ask(dx, dy, dx + ovx - sx, dy + ovy - sy, speed))
    tally[shown_flag] += 1
    if shown_flag != last and shown < 30:
        print(f"t={step/10:.1f}s  straight path {NAMES[shown_flag]}, steering {math.degrees(delta):+.1f} deg", flush=True)
        shown += 1
    last = shown_flag

    if conflicts:
        speed = max(0.0, speed - 0.6) if shown_flag == 2 else max(2.0, speed - 0.25)
    else:
        speed = min(CRUISE, speed + 0.25)

    beta = math.atan(LR / (LF + LR) * math.tan(delta))
    x += speed * math.cos(psi + beta) * 0.1
    y += speed * math.sin(psi + beta) * 0.1
    psi = max(-0.5, min(0.5, psi + speed / LR * math.sin(beta) * 0.1))
    car = (x, y, psi)
    path.append((x, y, shown_flag))
    ys.append(y - y0)
    traci.vehicle.setSpeed("ego", speed)
    traci.vehicle.moveToXY("ego", "road", 0, x + 2.25 * math.cos(psi), y + 2.25 * math.sin(psi),
                           90 - math.degrees(psi), keepRoute=2)
    traci.polygon.setShape("region", region("ego"))
    traci.polygon.setColor("region", COLOURS[shown_flag])
    if x - x0 > 600:
        break

dur = max((step - t0) / 10, 0.1)
dist = car[0] - x0
summary = (f"Mode: {MODE}\n"
           f"Result: {'NO COLLISION' if hits == 0 else f'COLLISION ({hits} steps)'}\n"
           f"Distance covered: {dist:.0f} m in {dur:.0f} s (average {dist/dur:.1f} m/s)\n"
           f"Vehicles overtaken: {len(passed)}\n"
           f"Closest approach to any vehicle (centre to centre): {min_d:.1f} m\n"
           f"Sideways range used: {min(ys):.1f} m to {max(ys):.1f} m\n"
           f"Time steps safe / warning / danger: {tally[0]} / {tally[1]} / {tally[2]}\n")
print(summary)
open(f"results/laneless_{MODE}.txt", "w").write(summary)

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(14, 3.6))
    ax.scatter([p[0] for p in others], [p[1] for p in others], s=6, c="lightgray", label="other vehicles")
    for k, col in enumerate(("green", "orange", "red")):
        pts = [p for p in path if p[2] == k]
        ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=10, c=col, label=NAMES[k].lower())
    ax.axhline(y0 - 7, c="k")
    ax.axhline(y0 + 7, c="k")
    ax.set_xlabel("distance along the road (m)")
    ax.set_ylabel("sideways position (m)")
    ax.set_title(f"Ego path ({MODE}): no lane markings, superellipse safety region")
    ax.legend(loc="upper right", ncol=4, fontsize=8)
    fig.tight_layout()
    fig.savefig(f"results/laneless_{MODE}.png", dpi=150)
    print(f"saved results/laneless_{MODE}.png")
except ImportError:
    print("matplotlib is not installed, so no plot was saved (pip install matplotlib)")
input("Press Enter to close")
traci.close()
