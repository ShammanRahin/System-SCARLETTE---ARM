import sys, math, numpy as np
sys.path.insert(0, "/root/arm_ros/arm_v2_ros")
from arm_v2_ros.kin import Arm
a = Arm("/root/arm_ros/arm_limits.yaml")
def rollm(t):
    c, s = math.cos(t), math.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def tryp(p):
    p = np.array(p); th = math.atan2(p[1], p[0])
    u = np.array([math.cos(th), math.sin(th), 0.0]); y = np.array([-math.sin(th), math.cos(th), 0.0])
    q0 = np.zeros(6); q0[1] = math.pi / 2
    for tilt in range(90, -1, -10):
        x = math.cos(math.radians(tilt)) * u + np.array([0, 0, -math.sin(math.radians(tilt))])
        r0 = np.column_stack([x, y, np.cross(x, y)])
        for roll in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180):
            r = r0 @ rollm(math.radians(roll))
            q, ok = a.ik(p, r, q0)
            if ok:
                pp, _ = a.fk(q); return tilt, roll, np.round(np.degrees(q), 1), np.round(pp, 3)
    return None
for pt in [(0.30, 0.0, 0.0), (0.0, 0.30, 0.0), (0.3, 0.0, 0.1), (0.25, 0.1, 0.0), (0.15, 0.0, 0.0), (0.2, 0.0, 0.3)]:
    print(pt, tryp(pt))
print("reach map along +X (rows z, cols r); # = some claw angle works")
rs = [0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40]
print("       " + " ".join("%.2f" % r for r in rs))
for z in [0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40]:
    print("z=%.2f " % z + "    ".join("#" if tryp((r, 0.0, z)) else "." for r in rs))
