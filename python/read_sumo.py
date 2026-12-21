import csv, math, os, shutil, sys

# Find the TraCI library that comes with SUMO
home = os.environ.get("SUMO_HOME") or os.path.dirname(os.path.dirname(shutil.which("sumo")))
sys.path.append(os.path.join(home, "tools"))
import traci

def state(v):
    """Centre position (m), heading (rad) and speed (m/s) of a car."""
    x, y = traci.vehicle.getPosition(v)          # front bumper
    yaw = math.radians(90 - traci.vehicle.getAngle(v))
    half = traci.vehicle.getLength(v) / 2
    return x - half*math.cos(yaw), y - half*math.sin(yaw), yaw, traci.vehicle.getSpeed(v)

traci.start(["sumo", "-c", "sumo/highway.sumocfg", "--lanechange.duration", "3"])
with open("results/relative_positions.csv", "w", newline="") as f:
    out = csv.writer(f)
    out.writerow(["time", "car", "dx", "dy", "ego_speed", "ego_yaw"])
    step = 0
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        step += 1
        cars = traci.vehicle.getIDList()
        if "ego" not in cars:
            continue
        ex, ey, eyaw, ev = state("ego")
        traci.vehicle.setLaneChangeMode("ego", 0)   # no automatic lane changes
        traci.vehicle.setSpeedMode("ego", 0)   # test case: driver does not brake
        traci.vehicle.setSpeed("ego", 20)
        if "lead" in cars and math.dist(traci.vehicle.getPosition("ego"), traci.vehicle.getPosition("lead")) < 28:
            traci.vehicle.changeLane("ego", 1, 100)  # late lane change
        for v in cars:
            if v == "ego":
                continue
            x, y, _, _ = state(v)
            dx =  (x-ex)*math.cos(eyaw) + (y-ey)*math.sin(eyaw)   # ahead +
            dy = -(x-ex)*math.sin(eyaw) + (y-ey)*math.cos(eyaw)   # left +
            t = step / 10
            out.writerow([t, v, round(dx, 2), round(dy, 2), round(ev, 2), round(eyaw, 4)])
            if step % 20 == 0:
                print(f"t={t:5.1f}s  {v:5s} dx={dx:7.2f}  dy={dy:6.2f}")
traci.close()
