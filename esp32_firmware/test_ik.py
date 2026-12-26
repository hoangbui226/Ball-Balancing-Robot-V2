# IK check: python esp32_firmware/test_ik.py  (ports ik.c to Python, compares with a brute-force solve)
import math, re, sys
import os
src = open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "ik.c"), encoding="utf-8").read()
C = {k: float(v) for k, v in re.findall(r'static const float (\w+) = ([\d.]+)f', src)}
rt, L2, L1, Rb, h, mt, lv = (C[k] for k in ('top_radius', 'upper_arm', 'lower_arm', 'bottom_radius', 'height', 'max_theta', 'servo_level'))
s3 = math.sqrt(3)

def horn_angle(rho, z):
    dx = Rb - rho; k = (dx*dx + z*z + L1*L1 - L2*L2) / (2*L1); r = math.hypot(dx, z)
    if r < 1e-4 or abs(k/r) > 1: return None
    return math.degrees(math.atan2(z, dx) - math.acos(k/r))

def ik(theta, phi):  # same steps as ik_solve
    theta = min(max(theta, 0), mt); t, p = math.radians(theta), math.radians(phi)
    a, b, c = math.sin(t)*math.cos(p), math.sin(t)*math.sin(p), math.cos(t)
    q1, q3 = a - s3*b, a + s3*b
    d1, d2, d3 = math.sqrt(4*c*c+q1*q1), math.sqrt(c*c+a*a), math.sqrt(4*c*c+q3*q3)
    x1, y1, z1 = -rt*c/d1, s3*rt*c/d1, h + rt*q1/d1
    x2, z2 = rt*c/d2, h - rt*a/d2
    x3, y3, z3 = -rt*c/d3, -s3*rt*c/d3, h + rt*q3/d3
    r = [horn_angle(math.hypot(x1, y1), z1), horn_angle(x2, z2), horn_angle(math.hypot(x3, y3), z3)]
    return None if None in r else [lv + v for v in r]  # servo deg

def brute(theta, phi, az):  # independent: joint on tilted plane in arm plane, scan horn angle
    t, p = math.radians(theta), math.radians(phi)
    a, b, c = math.sin(t)*math.cos(p), math.sin(t)*math.sin(p), math.cos(t)
    k = (a*math.cos(az) + b*math.sin(az)) / c; tt = rt/math.sqrt(1+k*k); rho, z = tt, h - k*tt
    best = min(((abs(math.hypot(Rb - L1*math.cos(math.radians(B/100)) - rho, L1*math.sin(math.radians(B/100)) - z) - L2), B/100)
                for B in range(-6000, 6001)))
    return best[1]

lvl = ik(0, 0); assert all(abs(v - lv) < 1e-4 for v in lvl), lvl
worst = 0; maxhorn = 0
for th in (5, 10, 18, 20):
    for phi in range(0, 360, 15):
        r = ik(th, phi); assert r is not None, (th, phi)
        for v, az in zip(r, (120, 0, 240)):
            worst = max(worst, abs(v - lv - brute(th, phi, math.radians(az))))
            if th == 18: maxhorn = max(maxhorn, abs(v - lv))
# tilting toward an arm lowers that arm's horn
for phi, idx in ((120, 0), (0, 1), (240, 2)):
    assert ik(10, phi)[idx] < lv, (phi, ik(10, phi))
assert ik(25, 0) == ik(20, 0)  # clamped to max_theta
print(f"level -> {lvl}; max diff vs brute force {worst:.3f} deg; max horn at 18 deg tilt {maxhorn:.1f} deg; all checks passed")
