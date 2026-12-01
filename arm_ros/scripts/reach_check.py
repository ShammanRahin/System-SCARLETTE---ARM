import sys, math, numpy as np
sys.path.insert(0, "/root/arm_ros/arm_v2_ros")
from arm_v2_ros.kin import Arm
a = Arm("/root/arm_ros/arm_limits.yaml")
print("limits deg:", [(round(math.degrees(l)), round(math.degrees(h))) for l, h in zip(a.qmin, a.qmax)])
rng = np.random.default_rng(1)
best = (9, None)
pts = []
for _ in range(200000):
    q = a.qmin + rng.random(6) * (a.qmax - a.qmin)
    p, r = a.fk(q)
    pts.append(p[2])
    if p[2] < best[0]:
        best = (p[2], q.copy(), p.copy())
print("lowest tip z over limits: %.3f m at xyz %s" % (best[0], np.round(best[2], 3)))
print("q (deg):", np.round(np.degrees(best[1]), 1))
q0 = np.zeros(6); q0[1] = math.pi / 2
p0, _ = a.fk(q0); print("home tip xyz:", np.round(p0, 3))
print("lowest tip z by horizontal radius (m):")
bins = {}
for _ in range(300000):
    q = a.qmin + rng.random(6) * (a.qmax - a.qmin)
    p, r = a.fk(q)
    k = round(math.hypot(p[0], p[1]) * 20) / 20
    if k not in bins or p[2] < bins[k]:
        bins[k] = p[2]
for k in sorted(bins):
    print("  r=%.2f  zmin=%.3f" % (k, bins[k]))
