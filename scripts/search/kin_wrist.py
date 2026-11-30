import sys, json, time
exec(open('scripts/search/kin_search.py', encoding='utf-8').read().split("if __name__ == '__main__':")[0])
_seeds = seeds
def seeds(p, R, s, rng, n_rand=6):
    return _seeds(p, R, s, rng, n_rand)
sl, el = float(sys.argv[1]), float(sys.argv[2]); out = sys.argv[3]
rows = []; t0 = time.time()
for w in (-0.25, -0.20, -0.15, -0.10, 0.10, 0.15, 0.20, 0.25):
    for L1 in (0.30, 0.35, 0.40, 0.45, 0.50):
        for L2 in (0.30, 0.35, 0.40, 0.45, 0.50):
            for s in (0.0, 0.05, 0.10):
                for f in (-0.10, -0.05, 0.0, 0.05):
                    configure(L1, L2, s, f, sl, el, w); rng = np.random.default_rng(0); res = {}
                    for k in ('lean_forward', 'seated', 'portrait', 'reclined', 'standing'):
                        b = best_solution(k, s, rng)
                        res[k] = None if b is None else {kk: (float(v) if kk != 'q' else [float(x) for x in v]) for kk, v in b.items()}
                        if res[k] is None or res[k]['margin'] < -30: break
                    worst = min((res[k]['margin'] if res.get(k) else -9999) for k in A.POSES)
                    rows.append({'w': w, 'L1': L1, 'L2': L2, 's': s, 'f': f, 'worst': worst, 'res': res})
    print('w', w, f'{time.time()-t0:.0f}s pass {sum(r["worst"]>=0 for r in rows)}', flush=True)
json.dump(rows, open(out, 'w'))
print('done')
