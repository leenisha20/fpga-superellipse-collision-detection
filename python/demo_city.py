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

traci.start(["sumo-gui", "-c", "sumo/city.sumocfg", "--delay", "100"])
COLOURS = [(0, 180, 0), (255, 170, 0), (255, 0, 0)]
T, CRUISE = 2.0, 14.0
speed, step, hits, started, rl_set = 12.0, 0, 0, False, False
prev_h, cause, min_gap, tally, log = None, None, 999.0, [0, 0, 0], []

def note(msg):
    print(msg, flush=True)
    log.append(msg)

def bicycle2(v, delta):
    x = y = yaw = 0.0
    beta = math.atan(LR / (LF + LR) * math.tan(delta))
    for _ in range(round(T / 0.1)):
        x += v * math.cos(yaw + beta) * 0.1
        y += v * math.sin(yaw + beta) * 0.1
        yaw += v / LR * math.sin(beta) * 0.1
    return x, y

while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step += 1
    cars = traci.vehicle.getIDList()
    if "ego" not in cars:
        if started:
            break
        continue
    if not started:
        started = True
        traci.vehicle.setSpeedMode("ego", 0)
        traci.polygon.add("region", region("ego"), COLOURS[0], fill=False, layer=10, lineWidth=0.4)
        traci.gui.trackVehicle("View #0", "ego")
        traci.gui.setZoom("View #0", 500)
    if "rl" in cars and not rl_set:
        traci.vehicle.setSpeedMode("rl", 0)
        traci.vehicle.setSpeed("rl", 14)
        rl_set = True
        note(f"t={step/10}s  EVENT: car rl will run the red light")
    if "ego" in traci.simulation.getCollidingVehiclesIDList():
        hits += 1

    ex, ey, h = centre("ego")
    delta = 0.0
    if prev_h is not None and speed > 0.5:
        dh = (h - prev_h + math.pi) % (2 * math.pi) - math.pi
        delta = math.atan((LF + LR) * dh / 0.1 / speed)
    prev_h = h
    px, py = bicycle2(speed, delta)

    obstacles = []                         # name, dx, dy, speed along ego, speed sideways, stop distance
    for c in cars:
        if c == "ego":
            continue
        ox, oy, oh = centre(c)
        if math.dist((ex, ey), (ox, oy)) > 70:
            continue
        dx = (ox-ex)*math.cos(h) + (oy-ey)*math.sin(h)
        dy = -(ox-ex)*math.sin(h) + (oy-ey)*math.cos(h)
        ov = traci.vehicle.getSpeed(c)
        obstacles.append((c, dx, dy, ov*math.cos(oh-h), ov*math.sin(oh-h), None))
        if abs(dy) < 2.0 and dx > 0:
            min_gap = min(min_gap, dx - (traci.vehicle.getLength(c) + 4.5) / 2)
    tls = traci.vehicle.getNextTLS("ego")
    if tls and tls[0][3] in "ry" and tls[0][2] < 60:
        d = tls[0][2]
        obstacles.append(("red light", d + 2.25, 0.0, 0.0, 0.0, d))

    worst, limit, threat = 0, CRUISE, None
    for c, dx, dy, ovx, ovy, stop_d in obstacles:
        values = (dx, dy, dx + ovx*T - px, dy + ovy*T - py, 10 + speed)
        print(*(round(n*10) for n in values), file=verilog.stdin, flush=True)
        flag = int(verilog.stdout.readline())
        worst = max(worst, flag)
        if flag >= 1 and dx > -1:
            lim = math.sqrt(2 * 3 * max(stop_d - 3, 0)) if stop_d is not None else max(0.0, ovx - 2)
            if lim < limit:
                limit, threat = lim, c
    tally[worst] += 1
    if threat != cause:
        cause = threat
        note(f"t={step/10}s  " + (f"{threat}: SLOWING / STOPPING" if threat else "clear: speeding up"))

    speed = max(limit, speed - 0.6) if limit < speed else min(limit, speed + 0.25)
    traci.vehicle.setSpeed("ego", speed)
    traci.polygon.setShape("region", region("ego"))
    traci.polygon.setColor("region", COLOURS[worst])

result = "NO COLLISION" if hits == 0 else f"COLLISION ({hits} steps)"
summary = (f"Result: {result}\nSmallest gap to a car ahead in the same lane: {min_gap:.1f} m\n"
           f"Time steps safe / warning / danger: {tally[0]} / {tally[1]} / {tally[2]}\n")
print(summary)
open("results/city_summary.txt", "w").write(summary + "\n" + "\n".join(log) + "\n")
input("Press Enter to close")
traci.close()
