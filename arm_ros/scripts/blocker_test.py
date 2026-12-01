import sys, math, numpy as np
sys.path.insert(0, "/root/arm_ros/arm_v2_ros")
from arm_v2_ros.kin import Arm
exec(open("/mnt/c/Users/Rahin/Documents/arm_v2_parts/arm_ros/scripts/click_test.py").read().split("for pt in")[0])
pts = [(r, 0.0, z) for r in (0.15, 0.2, 0.25, 0.3, 0.35) for z in (0.0, 0.1, 0.2)]
def count():
    return sum(1 for p in pts if tryp(p))
print("baseline reachable of %d:" % len(pts), count())
names = ["J1", "J2", "J3", "J4", "J5", "J6"]
lo0, hi0 = a.qmin.copy(), a.qmax.copy()
for j in range(6):
    a.qmin[:], a.qmax[:] = lo0, hi0
    a.qmin[j], a.qmax[j] = -math.pi, math.pi
    print("relax", names[j], "->", count())
a.qmin[:], a.qmax[:] = lo0, hi0
