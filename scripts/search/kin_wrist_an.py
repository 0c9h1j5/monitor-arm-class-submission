import sys, json
exec(open('scripts/search/kin_search.py', encoding='utf-8').read().split("if __name__ == '__main__':")[0])
MASS0 = {n: (float(m.body_mass[m.body(n).id]), m.body_ipos[m.body(n).id].copy()) for n in ('arm_upper', 'arm_forearm', 'monitor_mount')}

def set_masses(L1, L2, w):
    mu = 0.3 + 0.7 * L1 / 0.40; m.body_mass[bid['arm_upper']] = mu; m.body_ipos[bid['arm_upper']] = [0, 0, 0.7 * L1 / 0.40 * L1 / 2 / mu]
    mf = 0.25 + 0.55 * L2 / 0.36; m.body_mass[bid['arm_forearm']] = mf; m.body_ipos[bid['arm_forearm']] = [0, 0, 0.55 * L2 / 0.36 * L2 / 2 / mf]
    mm_, ip = MASS0['monitor_mount']; m.body_ipos[MON] = ip if PREROLL[0] else ip + [w * 4.8 / (4.8 + 0.2), 0, 0]  # 브래킷 0.2 kg 포함 근사

def grav(q):
    d.qpos[:] = q; d.qvel[:] = 0; mujoco.mj_forward(m, d); return np.abs(d.qfrc_gravcomp.copy())

def path(L1, L2, s, f, w, sl, el, q0, p0, R0, p1, R1, key, n=80):
    configure(L1, L2, s, f, sl, el, w)
    Q, err = A.cartesian_path(m, dk, q0, p0, R0, p1, R1, n)
    if err > 1e-4: return None, Q, None
    worst = 1e9; tq = np.zeros(6)
    for q in Q:
        ev = evaluate_q(q, key); worst = min(worst, ev['margin']); tq = np.maximum(tq, grav(q))
    return worst, Q, tq

def full(r, sl, el):
    L1, L2, s, f, w = r['L1'], r['L2'], r['s'], r['f'], r['w']
    configure(L1, L2, s, f, sl, el, w); set_masses(L1, L2, w)
    res = r['res']; tq = np.zeros(6)
    for k in A.POSES: tq = np.maximum(tq, grav(np.array(res[k]['q'])))
    qs, qt = np.array(res['seated']['q']), np.array(res['standing']['q'])
    pS, RS = targets['seated']; pR, RR = targets['reclined']; pT, RT = targets['standing']; pP, RP = targets['portrait']
    w1, _, t1 = path(L1, L2, s, f, w, sl, el, qs, pS, RS, pR, RR, 'reclined')
    w2, Q2, t2 = path(L1, L2, s, f, w, sl, el, qt, pT, RT, pR, RR, 'reclined')
    pl = np.array([pS[0], pS[1], A.PIVOT_CENTER_Z + 0.006])
    a, Qa, _ = path(L1, L2, s, f, w, sl, el, qs, pS, RS, pl, RS, 'seated')
    b, Qb, _ = (None, None, None) if a is None else path(L1, L2, s, f, w, sl, el, Qa[-1], pl, RS, pl, RP, 'seated')
    c, Qc, _ = (None, None, None) if b is None else path(L1, L2, s, f, w, sl, el, Qb[-1], pl, RP, pP, RP, 'portrait')
    for t in (t1, t2):
        if t is not None: tq = np.maximum(tq, t)
    r05 = None
    if w2 is not None:
        configure(L1, L2, s, f, sl, el, w); T, _, _ = A.time_parameterize(m, dk, Q2); r05 = float(T[-1])
    return {'w': w, 'L1': L1, 'L2': L2, 's': s, 'f': f, 'reach': round(L1 + L2, 2),
            'wall': {k: round(res[k]['wall']) for k in A.POSES}, 'desk': {k: round(res[k]['desk']) for k in A.POSES},
            'self': {k: round(res[k]['self']) for k in A.POSES},
            'grav_max': [round(x, 1) for x in tq], 'brake_1.5x': [round(1.5 * x, 1) for x in tq],
            'path_recline': None if w1 is None else round(w1, 1), 'path_stand2rec': None if w2 is None else round(w2, 1),
            'path_pivot': None if None in (a, b, c) else round(min(a, b, c), 1), 'r05_traj_s': None if r05 is None else round(r05, 2)}

if __name__ == '__main__':
    fn, sl, el = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    rows = json.load(open(fn)); ok = [r for r in rows if r['worst'] >= 0]
    print(len(ok), 'pass')
    outs = [full(r, sl, el) for r in ok]
    json.dump(outs, open(fn.replace('.json', '_full.json'), 'w'), ensure_ascii=False)
    for o in sorted(outs, key=lambda o: o['grav_max'][1]):
        print(json.dumps(o, ensure_ascii=False))
