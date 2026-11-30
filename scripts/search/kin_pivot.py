import sys, json
exec(open('scripts/search/kin_wrist_an2.py', encoding='utf-8').read().rsplit("if __name__ == '__main__':", 1)[0])
def pivot_try(r, sl, el, dy):
    L1, L2, s, f, w = r['L1'], r['L2'], r['s'], r['f'], r['w']; res = r['res']
    pS, RS = targets['seated']; pP, RP = targets['portrait']
    pl = np.array([pS[0], pS[1] - dy, A.PIVOT_CENTER_Z + 0.006])
    best = None
    for qs in alts(np.array(res['seated']['q'])):
        a, Qa = seg_detail(L1, L2, s, f, w, sl, el, qs, pS, RS, pl, RS, 'seated')
        if a[0] != 'ok': cand = ('lift', a[1] if len(a) > 1 else a)
        else:
            b, Qb = seg_detail(L1, L2, s, f, w, sl, el, Qa[-1], pl, RS, pl, RP, 'seated')
            if b[0] != 'ok': cand = ('rotate', b[1])
            else:
                c, Qc = seg_detail(L1, L2, s, f, w, sl, el, Qb[-1], pl, RP, pP, RP, 'portrait')
                cand = ('descend', c[1]) if c[0] != 'ok' else ('OK', min(a[1], b[1], c[1]), np.vstack([Qa, Qb, Qc]))
        if best is None or cand[0] == 'OK' or (best[0] != 'OK' and isinstance(cand[1], float) and isinstance(best[1], float) and cand[1] > best[1]): best = cand
    return best
if __name__ == '__main__':
    found = []
    for fn, sl, el in ((sys.argv[1], 1.5, 2.7), (sys.argv[2], 2.0, 2.9)):
        rows = json.load(open(fn)); ok = [r for r in rows if r['worst'] >= 0]
        print('==', fn.split('/')[-1])
        for r in ok:
            out = []
            for dy in (0.0, 0.05, 0.10, 0.15, 0.20):
                b = pivot_try(r, sl, el, dy); out.append((dy, b[0], round(float(b[1]), 1) if not isinstance(b[1], tuple) else b[1]))
                if b[0] == 'OK': found.append((fn, sl, el, r, dy)); break
            print(r['w'], r['L1'], r['L2'], r['s'], r['f'], out)
    json.dump([{'fn': f, 'sl': a, 'el': b, 'cfg': {k: r[k] for k in ('w', 'L1', 'L2', 's', 'f')}, 'dy': dy} for f, a, b, r, dy in found], open('scripts/search/pivot_found.json', 'w'))
    print('pivot OK configs:', len(found))
