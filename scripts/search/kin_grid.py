import sys, json, time
sys.argv = [sys.argv[0]] + sys.argv[1:]
exec(open('scripts/search/kin_search.py', encoding='utf-8').read().split("if __name__ == '__main__':")[0])
sl, el = float(sys.argv[1]), float(sys.argv[2]); out = sys.argv[3]
Ls = [0.30, 0.35, 0.40, 0.45, 0.50, 0.55]; Ss = [0, 0.05, 0.10, 0.15, 0.20]; Fs = [-0.25, -0.20, -0.15, -0.10, -0.05, 0, 0.05, 0.10, 0.15, 0.20, 0.25]
rows = []; t0 = time.time(); n = 0
for L1 in Ls:
    for L2 in Ls:
        for s in Ss:
            for f in Fs:
                configure(L1, L2, s, f, sl, el); rng = np.random.default_rng(0)
                res = {}
                for k in A.POSES:
                    b = best_solution(k, s, rng)
                    res[k] = None if b is None else {kk: (float(v) if kk != 'q' else [float(x) for x in v]) for kk, v in b.items()}
                worst = min((r['margin'] if r else -9999) for r in res.values())
                rows.append({'L1': L1, 'L2': L2, 's': s, 'f': f, 'worst': worst, 'res': res}); n += 1
        print(f'{n} configs, {time.time()-t0:.0f}s, pass so far {sum(r["worst"] >= 0 for r in rows)}', flush=True)
json.dump(rows, open(out, 'w'))
print('done', time.time() - t0)
