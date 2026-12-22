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

traci.start(["sumo-gui", "-c", "sumo/traffic.sumocfg", "--delay", "150"])
COLOURS = [(0, 180, 0), (255, 170, 0), (255, 0, 0)]
speeds, car, target, speed, hits, step = {}, None, 0, 20.0, 0, 0

while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step += 1
    hits += "ego" in traci.simulation.getCollidingVehiclesIDList()
    cars = traci.vehicle.getIDList()
    if "ego" not in cars:
        break
    for c in cars:
        if c not in speeds:                      # first time we see this car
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

    x, y, psi = car
    want = math.atan((traci.lane.getShape(f"road_{target}")[0][1] - y) / 15)
    delta = max(-0.03, min(0.03, 0.5 * (want - psi)))
    px, py = bicycle(speed, delta)

    seen, worst, threat = {}, 0, None
    for c in cars:
        if c == "ego":
            continue
        ox, oy, _ = centre(c)
        dx = (ox-x)*math.cos(psi) + (oy-y)*math.sin(psi)
        dy = -(ox-x)*math.sin(psi) + (oy-y)*math.cos(psi)
        values = (dx, dy, dx + traci.vehicle.getSpeed(c) - px, dy - py, 10 + speed)
        print(*(round(n*10) for n in values), file=verilog.stdin, flush=True)
        flag = int(verilog.stdout.readline())
        lane = traci.vehicle.getLaneIndex(c)
        seen[c] = (dx, lane)
        worst = max(worst, flag)
        if flag == 2 and dx > 0 and lane == target:
            threat = c

    if threat:
        free = not any(l == 1 - target and -15 < d < 30 for d, l in seen.values())
        if free and seen[threat][0] > 15:
            target = 1 - target
            print(f"t={step/10}s  {threat} ahead: change to lane {target}", flush=True)
        else:
            speed = max(speeds[threat] - 2, speed - 0.8)
            print(f"t={step/10}s  {threat} ahead: braking, {speed:.1f} m/s", flush=True)
    else:
        speed = min(20.0, speed + 0.2)

    beta = math.atan(LR / (LF + LR) * math.tan(delta))
    x += speed * math.cos(psi + beta) * 0.1
    y += speed * math.sin(psi + beta) * 0.1
    psi += speed / LR * math.sin(beta) * 0.1
    car = (x, y, psi)
    traci.vehicle.setSpeed("ego", speed)
    traci.vehicle.moveToXY("ego", "road", target, x + 2.25*math.cos(psi), y + 2.25*math.sin(psi),
                           90 - math.degrees(psi), keepRoute=2)
    traci.polygon.setShape("region", region("ego"))
    traci.polygon.setColor("region", COLOURS[worst])
    if x > 700:
        break

print(f"Finished: ego collision steps = {hits}")
input("Press Enter to close")
traci.close()
