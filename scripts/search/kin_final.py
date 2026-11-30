import sys, json
exec(open('scripts/search/kin_pivot.py', encoding='utf-8').read().rsplit("if __name__ == '__main__':", 1)[0])
fn, tol = sys.argv[1], float(sys.argv[2]); sl, el = (float(sys.argv[3]), float(sys.argv[4])) if len(sys.argv) > 4 else (1.5, 2.7)
rows = json.load(open(fn)); ok = [r for r in rows if r['worst'] >= tol]
print(len(ok), 'static pass (tol', tol, ')', 'PREROLL', PREROLL[0], 'WRIST', WRIST_LIM[0])
res_all = []
for r in ok:
    L1, L2, s, f, w = r['L1'], r['L2'], r['s'], r['f'], r['w']
    chk = check(r, sl, el)
    piv = None
    for dy in (0.0, 0.05, 0.10, 0.15, 0.20):
        b = pivot_try(r, sl, el, dy)
        if b[0] == 'OK': piv = (dy, round(float(b[1]), 1), b[2]); break
        last = (dy, b[0], b[1] if not isinstance(b[1], tuple) else None)
    configure(L1, L2, s, f, sl, el, w); set_masses(L1, L2, w)
    tq = np.zeros(6)
    for k in A.POSES: tq = np.maximum(tq, grav(np.array(r['res'][k]['q'])))
    if piv:
        for q in piv[2]: tq = np.maximum(tq, grav(q))
    rec_ok = any(x[0] == 'ok' for x in chk['recline']); s2r_ok = any(x[0] == 'ok' for x in chk['stand2rec'])
    r05 = None
    if s2r_ok:
        pT, RT = targets['standing']; pR, RR = targets['reclined']
        for q0 in alts(np.array(r['res']['standing']['q'])):
            stt, Q2 = seg_detail(L1, L2, s, f, w, sl, el, q0, pT, RT, pR, RR, 'reclined')
            if stt[0] == 'ok':
                configure(L1, L2, s, f, sl, el, w); T, _, _ = A.time_parameterize(m, dk, Q2); r05 = round(float(T[-1]), 2); break
    o = {'w': w, 'L1': L1, 'L2': L2, 's': s, 'f': f, 'reach': round(L1 + L2, 2), 'static_worst': round(r['worst'], 1),
         'wall': {k: round(r['res'][k]['wall']) for k in A.POSES}, 'self': {k: round(r['res'][k]['self']) for k in A.POSES},
         'recline_ok': rec_ok, 'stand2rec_ok': s2r_ok, 'r05_traj_s': r05,
         'pivot': ('OK', piv[0], piv[1]) if piv else ('FAIL',) + tuple(str(x) for x in last),
         'grav_max_Nm': [round(x, 1) for x in tq], 'brake_1.5x_Nm': [round(1.5 * x, 1) for x in tq]}
    res_all.append(o); print(json.dumps(o, ensure_ascii=False))
json.dump(res_all, open(fn.replace('.json', f'_final_w{int(WRIST_LIM[0]*10)}.json'), 'w'), ensure_ascii=False)
