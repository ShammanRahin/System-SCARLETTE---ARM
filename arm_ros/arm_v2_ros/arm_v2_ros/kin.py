"""arm_v2 kinematics + URDF, built from arm_limits.yaml.  Units: metres / radians inside, degrees in the YAML.

Chain (zero pose = arm straight out along +X, horizontal):
  Rz(q1) . T(0,0,H) . Ry(-q2) . T(L1,0,0) . Ry(-q3) . T(L2,0,0) . Rx(q4) . Ry(-q5) . Rx(q6) . T(D,0,0)
J2, J3, J5 turn about -Y (positive = tip goes up); J1 about +Z; J4, J6 about +X.
J4, J5, J6 meet at one point (the wrist centre), so the IK is analytic.
"""
import math
import numpy as np
import yaml

NAMES = ["J1", "J2", "J3", "J4", "J5", "J6", "GRIPPER"]


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Arm:
    def __init__(self, yaml_path):
        self.cfg = yaml.safe_load(open(yaml_path))
        g = self.cfg["geometry"]
        self.H = g["shoulder_height"] / 1000.0
        self.L1 = g["upper_arm"] / 1000.0
        self.L2 = g["forearm_to_wrist"] / 1000.0
        self.D = g["tool_offset"] / 1000.0
        J = self.cfg["joints"]
        self.qmin = np.radians([J[n]["min"] for n in NAMES[:6]])
        self.qmax = np.radians([J[n]["max"] for n in NAMES[:6]])
        self.vmax = np.array([J[n]["max_speed"] for n in NAMES])      # deg/s
        self.gr_min = J["GRIPPER"]["min"]
        self.gr_max = J["GRIPPER"]["max"]

    # ---- forward kinematics ----
    def fk(self, q):
        q1, q2, q3, q4, q5, q6 = q
        rw = rx(q4) @ ry(-q5) @ rx(q6)
        inner = np.array([self.L1, 0, 0]) + ry(-q3) @ (np.array([self.L2, 0, 0]) + rw @ np.array([self.D, 0, 0]))
        p = rz(q1) @ (np.array([0, 0, self.H]) + ry(-q2) @ inner)
        r = rz(q1) @ ry(-(q2 + q3)) @ rw
        return p, r

    # ---- inverse kinematics ----
    def ik(self, p, r, qprev):
        """Returns (q, ok). ok=False -> pose unreachable inside the limits; q is the closest clamped try."""
        pc = np.asarray(p) - np.asarray(r) @ np.array([self.D, 0, 0])
        rr = math.hypot(pc[0], pc[1])
        q1 = math.atan2(pc[1], pc[0]) if rr > 1e-4 else qprev[0]
        z = pc[2] - self.H
        c3 = (rr * rr + z * z - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        reach_ok = abs(c3) <= 1.0
        c3 = max(-1.0, min(1.0, c3))
        cands = []
        for sgn in (1, -1):
            b = sgn * math.acos(c3)
            a = math.atan2(z, rr) - math.atan2(self.L2 * math.sin(b), self.L1 + self.L2 * math.cos(b))
            phi = a + b
            n = ry(phi) @ rz(-q1) @ np.asarray(r)
            sb = math.hypot(n[1, 0], n[2, 0])
            beta0 = math.atan2(sb, n[0, 0])
            if sb > 1e-6:
                al = math.atan2(n[1, 0], -n[2, 0])
                ga = math.atan2(n[0, 1], n[0, 2])
                wrists = [(al, beta0, ga), (al + math.pi, -beta0, ga + math.pi)]
            else:                                   # wrist singular: keep J4, put the rest in J6
                al = qprev[3]
                ga = math.atan2(n[2, 1], n[1, 1]) - al
                wrists = [(al, beta0, ga)]
            for (al, be, ga) in wrists:
                q = np.array([q1, a, b, wrap(al), wrap(-be), wrap(ga)])
                cands.append(q)
        best, best_cost, best_viol = None, 1e9, 1e9
        for q in cands:
            viol = float(np.sum(np.maximum(self.qmin - q, 0) + np.maximum(q - self.qmax, 0)))
            cost = float(np.sum(np.abs([wrap(q[i] - qprev[i]) for i in range(6)])))
            if viol < 1e-6:
                if best_viol > 1e-6 or cost < best_cost:
                    best, best_cost, best_viol = q, cost, 0.0
            elif best_viol > 1e-6 and viol < best_viol:
                best, best_viol = q, viol
        ok = reach_ok and best_viol < 1e-6
        if not ok:
            best = np.minimum(np.maximum(best, self.qmin), self.qmax)
        return best, ok

    # ---- URDF ----
    def urdf(self, mesh_dir, mesh_scale, ghost=False):
        H, L1, L2 = self.H, self.L1, self.L2
        col = "0.95 0.55 0.1 0.45" if ghost else "0.55 0.65 0.8 1.0"
        meshes = {"base_link": "a_base", "link1": "b_shoulder", "link2": "c_upper_arm",
                  "link3": "d_forearm", "link4": "e_wrist", "link6": "f_gripper"}
        # joint frame origin of each link in the base frame at zero pose (for mesh offsets)
        org = {"base_link": (0, 0, 0), "link1": (0, 0, 0), "link2": (0, 0, H), "link3": (L1, 0, H),
               "link4": (L1 + L2, 0, H), "link5": (L1 + L2, 0, H), "link6": (L1 + L2, 0, H)}
        s = ['<?xml version="1.0"?>', '<robot name="arm_v2">',
             f'<material name="m"><color rgba="{col}"/></material>']
        for link in ["base_link", "link1", "link2", "link3", "link4", "link5", "link6", "tcp"]:
            s.append(f'<link name="{link}">')
            if link in meshes:
                ox, oy, oz = (-c for c in org[link])
                s.append(f'<visual><origin xyz="{ox} {oy} {oz}"/><geometry><mesh filename="file://{mesh_dir}/{meshes[link]}.stl" '
                         f'scale="{mesh_scale} {mesh_scale} {mesh_scale}"/></geometry><material name="m"/></visual>')
            s.append('</link>')

        def joint(name, parent, child, xyz, axis, lim=True):
            i = int(name[-1]) - 1
            s.append(f'<joint name="{name}" type="revolute"><parent link="{parent}"/><child link="{child}"/>'
                     f'<origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}"/><axis xyz="{axis[0]} {axis[1]} {axis[2]}"/>'
                     f'<limit lower="{self.qmin[i]}" upper="{self.qmax[i]}" effort="1" velocity="{math.radians(self.vmax[i])}"/></joint>')

        joint("J1", "base_link", "link1", (0, 0, 0), (0, 0, 1))
        joint("J2", "link1", "link2", (0, 0, H), (0, -1, 0))
        joint("J3", "link2", "link3", (L1, 0, 0), (0, -1, 0))
        joint("J4", "link3", "link4", (L2, 0, 0), (1, 0, 0))
        joint("J5", "link4", "link5", (0, 0, 0), (0, -1, 0))
        joint("J6", "link5", "link6", (0, 0, 0), (1, 0, 0))
        s.append(f'<joint name="tcp_fixed" type="fixed"><parent link="link6"/><child link="tcp"/><origin xyz="{self.D} 0 0"/></joint>')
        s.append('</robot>')
        return "\n".join(s)
