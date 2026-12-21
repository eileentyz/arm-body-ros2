#!/usr/bin/env python3
"""Static torque, payload and current check for the v2 arms (mixed STS3250 / STS3215).

Reads the plain URDF, samples random poses of each arm (gravity along -Z of the body) and
reports, per joint, the worst holding torque, the share of the servo's rated and stall torque,
the payload the gripper tip could still hold, and the holding current at 12 V.

    pip install numpy trimesh
    python3 v2/tools/arm_torque_check.py [--samples 400000] [--side l]

Random sampling lands within 1 % of an optimiser's worst case for this arm.
"""
import argparse, os, re
import numpy as np
import trimesh

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'arm_body_v2_description')
G = 9.81
# 12 V datasheet values. Torque in N*m, current in A.
SERVOS = {
    'STS3250': dict(stall=4.90, rated=1.57, i_stall=4.2, i_idle=0.28),
    'STS3215': dict(stall=2.94, rated=0.98, i_stall=2.7, i_idle=0.20),
}
SERVO_OF_JOINT = {1: 'STS3250', 2: 'STS3250', 3: 'STS3215', 4: 'STS3215',
                  5: 'STS3215', 6: 'STS3215', 7: 'STS3215'}


def vec(text):
    return np.array([float(x) for x in text.split()])


def load_urdf(path):
    s = open(path).read()
    links, joints = {}, {}
    for name, body in re.findall(r'<link name="([^"]+)">(.*?)</link>', s, re.S):
        m = re.search(r'<inertial>\s*<origin[^>]*xyz="([^"]+)".*?<mass value="([^"]+)".*?<inertia ([^/]+)/>', body, re.S)
        if not m:
            continue
        I = {k: float(v) for k, v in re.findall(r'(i[xyz]{2})="([^"]+)"', m.group(3))}
        links[name] = dict(c=vec(m.group(1)), m=float(m.group(2)), I=np.array(
            [[I['ixx'], I['ixy'], I['ixz']], [I['ixy'], I['iyy'], I['iyz']], [I['ixz'], I['iyz'], I['izz']]]))
    for name, body in re.findall(r'<joint name="([^"]+)" type="revolute">(.*?)</joint>', s, re.S):
        joints[name] = dict(o=vec(re.search(r'<origin[^>]*xyz="([^"]+)"', body).group(1)),
                            a=vec(re.search(r'<axis xyz="([^"]+)"', body).group(1)),
                            child=re.search(r'<child link="([^"]+)"', body).group(1))
    return links, joints, s


def rot(a, q):
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    c, s = np.cos(q)[:, None, None], np.sin(q)[:, None, None]
    return np.eye(3) + s * K + (1 - c) * (K @ K)


def gripper_tip(side, urdf_text):
    """Point of the finger mesh farthest from the finger joint, in the finger frame."""
    vis = re.search(r'<link name="%s_finger">.*?<visual>\s*<origin[^>]*xyz="([^"]+)"' % side, urdf_text, re.S).group(1)
    mesh = trimesh.load(os.path.join(PKG, 'meshes', '%s_finger.stl' % side))
    P = mesh.vertices * 0.001 + vec(vis)
    return P[np.argmax(np.linalg.norm(P, axis=1))]


def analyse(links, joints, tip, side, n, seed=0):
    rng = np.random.default_rng(seed)
    names = ['%s_joint%d' % (side, i) for i in range(1, 8)]
    q = rng.uniform(-np.pi, np.pi, (n, 7))
    q[:, 6] = 0.0
    R = np.repeat(np.eye(3)[None], n, 0)
    p = np.zeros((n, 3))
    O, A, C, M, I = [], [], [], [], []
    for jn, qi in zip(names, q.T):
        J = joints[jn]
        p = p + R @ J['o']
        R = R @ rot(J['a'], qi)
        L = links[J['child']]
        O.append(p.copy()); A.append(R @ J['a'])
        C.append(p + R @ L['c']); M.append(L['m']); I.append(R @ L['I'] @ R.transpose(0, 2, 1))
    tip_w = p + R @ tip
    F = np.array([0.0, 0.0, -G])
    out = []
    for i in range(7):
        tau = np.zeros(n); inertia = np.zeros(n)
        for k in range(i, 7):
            r = C[k] - O[i]
            tau += np.einsum('nj,nj->n', A[i], np.cross(r, M[k] * F))
            rp = r - np.einsum('nj,nj->n', r, A[i])[:, None] * A[i]
            inertia += np.einsum('nj,njk,nk->n', A[i], I[k], A[i]) + M[k] * np.einsum('nj,nj->n', rp, rp)
        r = tip_w - O[i]
        rp = r - np.einsum('nj,nj->n', r, A[i])[:, None] * A[i]
        out.append(dict(tau=np.abs(tau).max(), inertia=inertia.max(),
                        tip_arm=np.linalg.norm(rp, axis=1).max()))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--samples', type=int, default=400000)
    ap.add_argument('--side', default='l', choices=['l', 'r'])
    ap.add_argument('--urdf', default=os.path.join(PKG, 'urdf', 'arm_body_v2.urdf'))
    args = ap.parse_args()
    links, joints, text = load_urdf(args.urdf)
    arm_mass = sum(links['%s_link%d' % (args.side, k)]['m'] for k in range(1, 7)) + links['%s_finger' % args.side]['m']
    print('Arm mass (%s): %.3f kg, robot total: %.3f kg' % (args.side, arm_mass, sum(l['m'] for l in links.values())))
    res = analyse(links, joints, gripper_tip(args.side, text), args.side, args.samples)
    print('| Joint | Servo | Worst hold (N·m) | % of rated | % of stall | Tip payload at rated (g) | '
          'Tip payload at 50% stall (g) | Hold current (A) | Max inertia (kg·m²) |')
    print('|---|---|---|---|---|---|---|---|---|')
    for j, r in enumerate(res, start=1):
        sv = SERVO_OF_JOINT[j]; S = SERVOS[sv]
        pay = lambda lim: max(0.0, (lim - r['tau']) / (G * r['tip_arm'])) * 1000 if r['tip_arm'] > 0.02 else float('nan')
        cur = S['i_idle'] + (S['i_stall'] - S['i_idle']) * r['tau'] / S['stall']
        print('| %d | %s | %.3f | %.0f %% | %.0f %% | %.0f | %.0f | %.2f | %.2e |' % (
            j, sv, r['tau'], 100 * r['tau'] / S['rated'], 100 * r['tau'] / S['stall'],
            pay(S['rated']), pay(0.5 * S['stall']), cur, r['inertia']))


if __name__ == '__main__':
    main()
