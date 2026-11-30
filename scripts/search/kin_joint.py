import sys, json
exec(open('scripts/search/kin_pivot.py', encoding='utf-8').read().rsplit("if __name__ == '__main__':", 1)[0])
def all_solutions(key, n=60, seed=0):
    p, R = targets[key]; rng = np.random.default_rng(seed); sols = []
    for _ in range(n):
        q, e = A.ik(m, dk, rng.uniform(m.jnt_range[:, 0], m.jnt_range[:, 1]), p, R, iters=300)
        if e > 1e-5: continue
        ev = evaluate_q(q, key)
        if ev['margin'] < -0.5: continue
        if all(np.max(np.abs(q - s_[0])) > 0.05 for s_ in sols): sols.append((q, ev['margin']))
    return sols
def joint_path(qa, qb, key_a, key_b, n=60):
    worst = 1e9
    for i in range(n + 1):
        t = i / n; q = (1 - t) * qa + t * qb
        ev = evaluate_q(q, key_b if t > 0.5 else key_a); worst = min(worst, ev['margin'])
        if worst < -0.5: return worst, None
    return worst, np.array([(1 - i / n) * qa + i / n * qb for i in range(n + 1)])
def best_joint_path(ka, kb):
    A_ = all_solutions(ka); B_ = all_solutions(kb); best = (-1e9, None, None)
    for qa, _ in A_:
        for qb, _ in B_:
            w_, Q = joint_path(qa, qb, ka, kb)
            if w_ > best[0]: best = (w_, Q, (qa, qb))
    return best, len(A_), len(B_)
fn, sl, el = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
rows = json.load(open(fn)); ok = [r for r in rows if r['worst'] >= -0.5]
for r in ok:
    L1, L2, s, f, w = r['L1'], r['L2'], r['s'], r['f'], r['w']
    configure(L1, L2, s, f, sl, el, w)
    (w1, Q1, _), na, nb = best_joint_path('seated', 'reclined')
    (w2, Q2, _), nc, nd = best_joint_path('standing', 'reclined')
    r05 = None
    if Q2 is not None:
        configure(L1, L2, s, f, sl, el, w); T, _, _ = A.time_parameterize(m, dk, Q2); r05 = round(float(T[-1]), 2)
    print(json.dumps({'w': w, 'L1': L1, 'L2': L2, 's': s, 'f': f, 'sols': [na, nb, nc, nd],
                      'recline_joint': round(w1, 1), 'stand2rec_joint': round(w2, 1), 'r05_traj_s': r05}))
