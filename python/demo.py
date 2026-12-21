import csv, math, os, shutil, sys
home = os.environ.get("SUMO_HOME") or os.path.dirname(os.path.dirname(shutil.which("sumo")))
sys.path.append(os.path.join(home, "tools"))
import traci

flags = {}   # worst Verilog flag at each time step
with open("results/relative_positions.csv") as f, open("results/verilog_flags.txt") as g:
    for row, flag in zip(csv.DictReader(f), g):
        t = round(float(row["time"]) * 10)
        flags[t] = max(flags.get(t, 0), int(flag))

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
    traci.vehicle.setSpeed("ego", 20)
    if "lead" in cars and math.dist(traci.vehicle.getPosition("ego"), traci.vehicle.getPosition("lead")) < 28:
        traci.vehicle.changeLane("ego", 1, 100)
    flag = flags.get(step, 0)
    if not drawn:
        traci.polygon.add("region", region("ego"), COLOURS[0], fill=False, layer=10, lineWidth=0.4)
        traci.gui.trackVehicle("View #0", "ego")
        traci.gui.setZoom("View #0", 1200)
        drawn = True
    traci.polygon.setShape("region", region("ego"))
    traci.polygon.setColor("region", COLOURS[flag])
    if flag != last:
        print(f"t={step/10}s  {NAMES[flag]}", flush=True)
        last = flag
print("Press Enter to close", flush=True)
input()
traci.close()
