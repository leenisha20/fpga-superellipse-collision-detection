import csv, math

LF, LR = 1.4, 1.4      # centre to front/rear axle (m)
T = 1.0                # prediction time (s)
B = 25                 # half-width in decimetres (2.5 m)

def bicycle(v, delta, T, dt=0.1):
    """Kinematic bicycle model: ego position after T seconds."""
    x = y = yaw = 0.0
    beta = math.atan(LR / (LF + LR) * math.tan(delta))
    for _ in range(round(T / dt)):
        x += v * math.cos(yaw + beta) * dt
        y += v * math.sin(yaw + beta) * dt
        yaw += v / LR * math.sin(beta) * dt
    return x, y

def inside(dx, dy, a, b):
    """Integer superellipse test, no division, same as the FPGA."""
    return (dx*b)**4 + (dy*a)**4 <= (a*b)**4

prev, count, max_delta = {}, [0, 0, 0], 0.0
with open("results/relative_positions.csv") as f, open("results/vectors.csv", "w", newline="") as g:
    out = csv.writer(g)
    out.writerow(["dx", "dy", "dx_pred", "dy_pred", "a", "flag"])
    for r in csv.DictReader(f):
        t, dx, dy, v, yaw = (float(r[k]) for k in ("time", "dx", "dy", "ego_speed", "ego_yaw"))
        other_v, delta = v, 0.0
        if r["car"] in prev:
            t0, dx0, yaw0 = prev[r["car"]]
            other_v = v + (dx - dx0) / (t - t0)
            if v > 0.1:
                delta = math.atan((LF + LR) * (yaw - yaw0) / (t - t0) / v)
        prev[r["car"]] = (t, dx, yaw)
        max_delta = max(max_delta, abs(delta))

        ex, ey = bicycle(v, delta, T)
        a = round((10 + v) * 10)
        now = (round(dx*10), round(dy*10))
        pred = (round((dx + other_v*T - ex)*10), round((dy - ey)*10))
        flag = 2 if inside(*now, a, B) else 1 if inside(*pred, a, B) else 0
        count[flag] += 1
        out.writerow([*now, *pred, a, flag])

print(f"safe={count[0]}  warning={count[1]}  danger={count[2]}")
print(f"max steering = {math.degrees(max_delta):.2f} degrees")
