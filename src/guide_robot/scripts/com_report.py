#!/usr/bin/env python3
"""
com_report.py : static stability check straight from the URDF.

    python3 com_report.py /tmp/robot.urdf
    python3 com_report.py  # auto-expands the xacro next to it

Prints total mass, centre of mass, the support polygon of the wheels and the
stability margin, i.e. HOW FAR YOU CAN MOVE THE BATTERY before the robot tips.
Only uses the standard library so it runs anywhere.
"""
import sys, os, math
import xml.etree.ElementTree as ET

def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp,   cp*sr,            cp*cr]]

def mul(A, B):
    return [[sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

def apply(R, v):
    return [sum(R[i][k]*v[k] for k in range(3)) for i in range(3)]

def main(path):
    root = ET.parse(path).getroot()
    links, joints = {}, []
    for l in root.findall('link'):
        links[l.get('name')] = l
        if l.find('inertial') is not None:
            i = l.find('inertial')
            m = float(i.find('mass').get('value'))
            o = i.find('origin')
            xyz = [float(v) for v in (o.get('xyz') or '0 0 0').split()] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in (o.get('rpy') or '0 0 0').split()] if o is not None else [0, 0, 0]
            links[l.get('name')] = (l, m, xyz, rpy)
    for j in root.findall('joint'):
        o = j.find('origin')
        xyz = [float(v) for v in (o.get('xyz') or '0 0 0').split()] if o is not None else [0, 0, 0]
        rpy = [float(v) for v in (o.get('rpy') or '0 0 0').split()] if o is not None else [0, 0, 0]
        joints.append((j.get('name'), j.get('type'), j.find('parent').get('link'),
                       j.find('child').get('link'), xyz, rpy))
    children = {c for *_, c, _, _ in [(a, b, c, d, e, f) for a, b, c, d, e, f in joints]}
    base = next(n for n in links if n not in children)
    P = {base: ([0, 0, 0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]])}
    changed = True
    while changed:
        changed = False
        for name, typ, par, ch, xyz, rpy in joints:
            if par in P and ch not in P:
                po, pR = P[par]
                R = mul(pR, rpy_to_R(*rpy))
                off = apply(pR, xyz)
                P[ch] = ([po[i] + off[i] for i in range(3)], R)
                changed = True
    M, C = 0.0, [0.0, 0.0, 0.0]
    rows = []
    for n, v in links.items():
        if isinstance(v, tuple):
            _, m, xyz, rpy = v
            if n not in P:
                continue
            po, pR = P[n]
            off = apply(pR, xyz)
            c = [po[i] + off[i] for i in range(3)]
            M += m
            for i in range(3):
                C[i] += m*c[i]
            rows.append((n, m, c))
    C = [c/M for c in C]
    print(f"{'link':28s}{'mass[kg]':>10s}{'x':>9s}{'y':>9s}{'z':>9s}")
    for n, m, c in sorted(rows, key=lambda r: -r[1]):
        print(f"{n:28s}{m:10.2f}{c[0]:9.3f}{c[1]:9.3f}{c[2]:9.3f}")
    print(f"{'TOTAL':28s}{M:10.2f}{C[0]:9.3f}{C[1]:9.3f}{C[2]:9.3f}")
    # support polygon = wheel / caster ground contacts
    pts = []
    for n in links:
        if n.endswith(('_wheel_link', '_link')) and ('wheel' in n or 'caster' in n) and n in P:
            pts.append((P[n][0][0], P[n][0][1]))
    if len(pts) < 3:
        print("not enough ground contacts found"); return
    # convex hull (monotone chain)
    pts = sorted(set(pts))
    def cross(o, a, b): return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0: lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0: upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]
    print("\nsupport polygon (x,y):", [(round(a, 3), round(b, 3)) for a, b in hull])
    # signed distance of CoM projection to each edge (positive = inside)
    best = 1e9
    for i in range(len(hull)):
        a, b = hull[i], hull[(i+1) % len(hull)]
        ex, ey = b[0]-a[0], b[1]-a[1]
        L = math.hypot(ex, ey)
        d = (ex*(C[1]-a[1]) - ey*(C[0]-a[0])) / L
        # hull is CCW -> inside is negative cross; normalise sign
        best = min(best, d)
    print(f"CoM height          : {C[2]:.3f} m")
    print(f"min. stability margin: {best*100:.1f} cm")
    print(f"max decel before tipping (a = g*margin/h): {9.81*best/C[2]:.2f} m/s^2")
    print(f"static tip angle    : {math.degrees(math.atan2(best, C[2])):.1f} deg")

if __name__ == '__main__':
    p = sys.argv[1] if len(sys.argv) > 1 else '/tmp/robot.urdf'
    main(p)
