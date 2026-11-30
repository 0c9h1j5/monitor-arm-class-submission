import sys, json
exec(open('scripts/search/kin_wrist_an.py', encoding='utf-8').read().rsplit("if __name__ == '__main__':", 1)[0])
wrap = lambda x: (x + np.pi) % (2 * np.pi) - np.pi
def alts(q):
    q2 = q.copy(); q2[3] = wrap(q[3] + np.pi); q2[4] = wrap(np.pi - q[4]); q2[5] = wrap(q[5] + np.pi)
    return [q, q2]
def seg_detail(L1, L2, s, f, w, sl, el, q0, p0, R0, p1, R1, key, n=80):
    configure(L1, L2, s, f, sl, el, w)
    Q, err = A.cartesian_path(m, dk, q0, p0, R0, p1, R1, n)
    if err > 1e-4:
        return ('ik', round(err, 4)), Q
    worst = None
    for i, q in enumerate(Q):
        ev = evaluate_q(q, key)
        if worst is None or ev['margin'] < worst[1]['margin']: worst = (i, ev)
    i, ev = worst
    return ('ok' if ev['margin'] >= -0.5 else 'fail', round(ev['margin'], 1), round(ev['wall']), round(ev['desk']), round(ev['self']), ev['ncon'], i), Q
def contact_names(q, key):
    kid = m.key(key).id; d.qpos[:] = q; d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3); d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4); mujoco.mj_forward(m, d)
    return [(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in d.contact[:d.ncon]]
def check(r, sl, el):
    L1, L2, s, f, w = r['L1'], r['L2'], r['s'], r['f'], r['w']; res = r['res']
    pS, RS = targets['seated']; pR, RR = targets['reclined']; pT, RT = targets['standing']; pP, RP = targets['portrait']
    pl = np.array([pS[0], pS[1], A.PIVOT_CENTER_Z + 0.006])
    out = {}
    best = None
    for qs in alts(np.array(res['seated']['q'])):
        a, Qa = seg_detail(L1, L2, s, f, w, sl, el, qs, pS, RS, pl, RS, 'seated')
        if a[0] != 'ok': cand = ('lift', a); 
        else:
            b, Qb = seg_detail(L1, L2, s, f, w, sl, el, Qa[-1], pl, RS, pl, RP, 'seated')
            if b[0] != 'ok':
                cand = ('rotate', b, contact_names(Qb[b[6]] if b[0] == 'fail' else Qb[-1], 'seated') if b[0]=='fail' else None)
            else:
                c, Qc = seg_detail(L1, L2, s, f, w, sl, el, Qb[-1], pl, RP, pP, RP, 'portrait')
                cand = ('descend', c) if c[0] != 'ok' else ('pivot ok', c)
        if best is None or cand[0] == 'pivot ok': best = cand
    out['pivot'] = best
    r1 = [seg_detail(L1, L2, s, f, w, sl, el, q, pS, RS, pR, RR, 'reclined')[0] for q in alts(np.array(res['seated']['q']))]
    r2 = [seg_detail(L1, L2, s, f, w, sl, el, q, pT, RT, pR, RR, 'reclined')[0] for q in alts(np.array(res['standing']['q']))]
    out['recline'] = r1; out['stand2rec'] = r2
    return out
if __name__ == '__main__':
    for fn, sl, el in ((sys.argv[1], 1.5, 2.7), (sys.argv[2], 2.0, 2.9)):
        rows = json.load(open(fn)); ok = [r for r in rows if r['worst'] >= 0]
        print('==', fn.split('/')[-1], len(ok))
        for r in ok:
            print(r['w'], r['L1'], r['L2'], r['s'], r['f'], check(r, sl, el))
