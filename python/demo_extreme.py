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

traci.start(["sumo-gui", "-c", "sumo/extreme.sumocfg", "--delay", "100"])
COLOURS = [(0, 180, 0), (255, 170, 0), (255, 0, 0)]
BRAKE = 0.6                      # 6 m/s2 braking, like a wet road
speeds, hold, log = {}, {}, []
car, target, from_lane, speed, step, cool = None, 1, 1, 20.0, 0, 0
hits = changes = brakes = 0
braking, cut_done, hb_step = False, False, None
min_gap, tally = 999.0, [0, 0, 0]

def note(msg):
    print(msg, flush=True)
    log.append(msg)

def lane_y(l):
    return traci.lane.getShape(f"road_{l}")[0][1]

while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step += 1
    if "ego" in traci.simulation.getCollidingVehiclesIDList():
        hits += 1
    cars = traci.vehicle.getIDList()
    if "ego" not in cars:
        break
    for c in cars:
        if c not in speeds:
            speeds[c] = traci.vehicle.getSpeed(c)
            traci.vehicle.setLaneChangeMode(c, 0)
            if c != "ego":
                traci.vehicle.setSpeed(c, speeds[c])
    if car is None:
        car = centre("ego")
        traci.vehicle.setSpeedMode("ego", 0)
        traci.polygon.add("region", region("ego"), COLOURS[0], fill=False, layer=10, lineWidth=0.4)
        traci.gui.trackVehicle("View #0", "ego")
        traci.gui.setZoom("View #0", 900)
    for c, (until, v) in list(hold.items()):
        if step >= until and c in cars:
            traci.vehicle.setSpeed(c, v)

    x, y, psi = car

    # hazard 1: the car ahead on the left brakes hard to a stop
    if hb_step is None and "hb" in cars and 0 < centre("hb")[0] - x < 70:
        traci.vehicle.slowDown("hb", 0, 2)
        hold["hb"] = (step + 21, 0)
        hb_step = step
        note(f"t={step/10}s  EVENT: car hb brakes hard to a stop")
    # hazard 2: a fast car cuts in front of ego and then slows down
    if not cut_done and "k1" in cars and 18 < centre("k1")[0] - x < 30:
        traci.vehicle.changeLane("k1", target, 100)
        traci.vehicle.slowDown("k1", 9, 3)
        hold["k1"] = (step + 31, 9)
        cut_done = True
        note(f"t={step/10}s  EVENT: car k1 cuts in to lane {target} and slows down")

    in_transit = abs(y - lane_y(target)) > 1.0
    lanes = {target, from_lane} if in_transit else {target}
    want = math.atan((lane_y(target) - y) / 15)
    delta = max(-0.03, min(0.03, 0.5 * (want - psi)))
    px, py = bicycle(speed, delta)

    seen, worst, threat = {}, 0, None
    for c in cars:
        if c == "ego":
            continue
        ox, oy, _ = centre(c)
        dx = (ox - x) * math.cos(psi) + (oy - y) * math.sin(psi)
        dy = -(ox - x) * math.sin(psi) + (oy - y) * math.cos(psi)
        values = (dx, dy, dx + traci.vehicle.getSpeed(c) - px, dy - py, 10 + speed)
        print(*(round(n * 10) for n in values), file=verilog.stdin, flush=True)
        flag = int(verilog.stdout.readline())
        lane = traci.vehicle.getLaneIndex(c)
        seen[c] = (dx, lane)
        worst = max(worst, flag)
        if abs(dy) < 2.0 and dx > 0:
            min_gap = min(min_gap, dx - (traci.vehicle.getLength(c) + 4.5) / 2)
        if flag >= 1 and dx > 0 and lane in lanes:
            if threat is None or dx < seen[threat][0]:
                threat = c
    tally[worst] += 1

    if threat:
        options = [l for l in (target - 1, target + 1) if 0 <= l <= 2
                   and not any(ln == l and -20 < d < 40 for d, ln in seen.values())]
        if options and cool == 0 and not in_transit and seen[threat][1] == target:
            from_lane, target = target, options[0]
            cool, changes = 40, changes + 1
            note(f"t={step/10}s  {threat} ahead: STEER to lane {target}")
        else:
            speed = max(0.0, max(traci.vehicle.getSpeed(threat) - 2, speed - BRAKE))
            if not braking:
                brakes += 1
                note(f"t={step/10}s  {threat} ahead: BRAKING")
            braking = True
    else:
        braking = False
        speed = min(20.0, speed + 0.2)
    cool = max(0, cool - 1)

    beta = math.atan(LR / (LF + LR) * math.tan(delta))
    x += speed * math.cos(psi + beta) * 0.1
    y += speed * math.sin(psi + beta) * 0.1
    psi += speed / LR * math.sin(beta) * 0.1
    car = (x, y, psi)
    traci.vehicle.setSpeed("ego", speed)
    traci.vehicle.moveToXY("ego", "road", target, x + 2.25 * math.cos(psi), y + 2.25 * math.sin(psi),
                           90 - math.degrees(psi), keepRoute=2)
    traci.polygon.setShape("region", region("ego"))
    traci.polygon.setColor("region", COLOURS[worst])
    if x > 850:
        break

result = "NO COLLISION" if hits == 0 else f"COLLISION ({hits} steps)"
summary = (f"Result: {result}\nLane changes: {changes}\nBraking events: {brakes}\n"
           f"Smallest gap to a car ahead in the same lane: {min_gap:.1f} m\n"
           f"Time steps safe / warning / danger: {tally[0]} / {tally[1]} / {tally[2]}\n")
print(summary)
open("results/extreme_summary.txt", "w").write(summary + "\n" + "\n".join(log) + "\n")
input("Press Enter to close")
traci.close()
