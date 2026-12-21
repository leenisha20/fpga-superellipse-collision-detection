import csv

CRASH = 6.5   # collision time reported by SUMO (s)

with open("results/relative_positions.csv") as f, open("results/vectors.csv") as g:
    rows = [(float(p["time"]), p["car"], int(v["flag"]))
            for p, v in zip(csv.DictReader(f), csv.DictReader(g))]

for name, level in (("warning", 1), ("danger", 2)):
    t = next((t for t, car, flag in rows if car == "lead" and flag >= level), None)
    if t is None:
        print(f"no {name}")
    else:
        print(f"first {name}: t={t:.1f}s, {CRASH - t:.1f}s before the crash")
