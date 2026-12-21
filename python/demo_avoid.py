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

traci.start(["sumo-gui", "-c", "sumo/highway.sumocfg", "--lanechange.duration", "3", "--delay", "500"])
COLOURS = [(0, 180, 0), (255, 170, 0), (255, 0, 0)]
NAMES = ["SAFE", "WARNING", "DANGER"]
step, drawn, last = 0, False, None
braking, speed = False, 20.0
steering, car = False, None
while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step += 1
    cars = traci.vehicle.getIDList()
    if "ego" not in cars:
        if drawn:
            print(f"t={step/10}s  COLLISION")
            break
        continue
    traci.vehicle.setLaneChangeMode("ego", 0)
    traci.vehicle.setSpeedMode("ego", 0)
    if braking:
        speed = max(0.0, speed - 0.8)   # 8 m/s2
    traci.vehicle.setSpeed("ego", speed)
    if not steering and not braking and "lead" in cars and math.dist(traci.vehicle.getPosition("ego"), traci.vehicle.getPosition("lead")) < 28:
        traci.vehicle.changeLane("ego", 1, 100)
    flag = check(cars)
    if flag == 2 and not steering and not braking:
        ex = centre("ego")[0]
        blocked = any(c != "ego" and traci.vehicle.getLaneIndex(c) == 1
                      and -15 < centre(c)[0] - ex < 20 for c in cars)
        if blocked:
            braking = True
            print("LANE BLOCKED - BRAKING", flush=True)
        else:
            steering, car = True, centre("ego")
            print("STEERING AROUND", flush=True)
    if steering:
        x, y, psi = car
        target = traci.lane.getShape("road_1")[0][1]          # left lane centre
        want = math.atan((target - y) / 15)                   # desired heading
        delta = max(-0.03, min(0.03, 0.5 * (want - psi)))     # steering angle
        beta = math.atan(LR / (LF + LR) * math.tan(delta))    # bicycle model
        x += speed * math.cos(psi + beta) * 0.1
        y += speed * math.sin(psi + beta) * 0.1
        psi += speed / LR * math.sin(beta) * 0.1
        car = (x, y, psi)
        traci.vehicle.moveToXY("ego", "road", 1, x + 2.25*math.cos(psi), y + 2.25*math.sin(psi),
                               90 - math.degrees(psi), keepRoute=2)
        if "lead" in cars and x - centre("lead")[0] > 40:
            print(f"t={step/10}s  PASSED - collision avoided", flush=True)
            break
    if not drawn:
        traci.polygon.add("region", region("ego"), COLOURS[0], fill=False, layer=10, lineWidth=0.4)
        traci.gui.trackVehicle("View #0", "ego")
        traci.gui.setZoom("View #0", 1200)
        drawn = True
    traci.polygon.setShape("region", region("ego"))
    traci.polygon.setColor("region", COLOURS[2 if braking else flag])
    if flag != last:
        print(f"t={step/10}s  {NAMES[flag]}", flush=True)
        last = flag
    if braking and traci.vehicle.getSpeed("ego") < 0.1:
        print(f"t={step/10}s  STOPPED - collision avoided", flush=True)
        break
print("Press Enter to close", flush=True)
input()
traci.close()
