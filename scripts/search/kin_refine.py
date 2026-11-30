import sys, json, time
exec(open('scripts/search/kin_search.py', encoding='utf-8').read().split("if __name__ == '__main__':")[0])
_seeds = seeds
def seeds(p, R, s, rng, n_rand=12):
    return _seeds(p, R, s, rng, n_rand)
sl, el = 2.0, 2.9
rows = []; t0 = time.time()
for L1 in (0.42, 0.44, 0.46, 0.48, 0.50):
    for L2 in (0.28, 0.30, 0.32, 0.34, 0.36, 0.38):
        for s in (0.0, 0.02, 0.04, 0.06):
            for f in (-0.10, -0.08, -0.06, -0.04, -0.02, 0.0):
                configure(L1, L2, s, f, sl, el); rng = np.random.default_rng(0); res = {}
                for k in ('lean_forward', 'seated', 'portrait', 'reclined', 'standing'):
                    b = best_solution(k, s, rng)
                    res[k] = None if b is None else {kk: (float(v) if kk != 'q' else [float(x) for x in v]) for kk, v in b.items()}
                    if res[k] is None or res[k]['margin'] < -20: break
                worst = min((res[k]['margin'] if res.get(k) else -9999) for k in A.POSES)
                rows.append({'L1': L1, 'L2': L2, 's': s, 'f': f, 'worst': worst, 'res': res})
    print(L1, f'{time.time()-t0:.0f}s pass {sum(r["worst"]>=0 for r in rows)}', flush=True)
json.dump(rows, open('scripts/search/grid_refine.json', 'w'))
for r in sorted(rows, key=lambda r: -r['worst'])[:8]:
    print(r['L1'], r['L2'], r['s'], r['f'], round(r['worst'], 1), {k: (round(v['margin'], 1) if v else None) for k, v in r['res'].items()},
          {k: (round(v['wall']), round(v['self'])) for k, v in r['res'].items() if v})
print('done')
