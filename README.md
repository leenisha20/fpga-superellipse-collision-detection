# FPGA-Based Collision Detection for Autonomous Vehicles
Superellipse safety region with a kinematic bicycle model, tested using SUMO.
The Verilog design is verified in simulation (not yet run on an FPGA board).

## Data flow
```mermaid
flowchart LR
  A[SUMO] --> B[Python: relative positions] --> C[Python: bicycle model prediction] --> D[Verilog: superellipse check] --> E[safe / warning / danger]
```

##DEMO


https://github.com/user-attachments/assets/4898b2eb-a465-4129-abf1-e728e9c993d7





## Method
A car is inside the safety region if (dx/a)^4 + (dy/b)^4 <= 1,
with a = 10 m + 1 s x ego speed and b = 2.5 m.

- danger: inside now
- warning: predicted to be inside after 1 s
- safe: neither

## Results (late lane change test, no braking)
| Item | Value |
|---|---|
| Test cases | 130 (90 safe, 12 warning, 28 danger) |
| Verilog vs Python mismatches | 0 |
| First warning | 2.8 s before collision |
| First danger | 1.8 s before collision |

![Waveform from an earlier test run](results/step6_waveform.png)

## Run (Git Bash, with SUMO and OSS CAD Suite)
    python python/read_sumo.py
    python python/superellipse.py
    iverilog -o results/sim.out rtl/*.v tb/tb_collision.v
    vvp results/sim.out

## Limitations
- Straight road, one test scenario
- Other cars are treated as centre points at constant forward speed
- Prediction and relative positions are computed in Python, not on the FPGA

### Planner update
The ego car now tries 7 sideways offsets from the reference line. The bicycle model predicts a 2 s path for each, and the Verilog superellipse check rejects offsets that put another vehicle inside the safety region. Other drivers brake when the ego car is in their path.
