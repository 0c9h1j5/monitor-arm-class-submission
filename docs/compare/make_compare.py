"""네 가지 안을 같은 기준으로 풀고 그림·표를 만든다 (docs/compare 전용).

안 (1) 데스커 길이 443 mm + 얇은 손목 모듈(J4~J6 RMD-X4, J3은 팔꿈치로)
안 (2) 지금 1,140 mm 팔 + B안 모듈(J1·J2·J3·J5 eRob80, J4·J6 eRob70)
안 (3) 443 mm + B안 모듈, 숙이기만 벽 여유 60 mm 허용
안 (4) 443 mm + B안 모듈, 숙이기 화면을 사용자 쪽으로 당김

같은 기준: 벽 80 mm(안 3의 숙이기만 60), 책상 50 mm, 자기 여유 5 mm, 접촉 0, 관절 한도(J1·J2 ±175°, J3 −20~80°, J4 ±90°, J5 ±70°).
자세마다 닫힌 해(팔꿈치 두 해)를 J2 부호를 맞춰 고르고, 치수 격자에서 가장 여유가 큰 것(안 되면 가장 덜 모자란 것)을 고른다.

실행 (저장소 루트):
    uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/make_compare.py
"""
from __future__ import annotations

import copy
import itertools
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import variants as V  # noqa: E402

A = V.A
OUT = HERE
POSE_KO = {"seated": "앉기", "lean_forward": "숙이기", "reclined": "기대기", "standing": "서기", "portrait": "세로"}
FONT = "/System/Library/Fonts/AppleSDGothicNeo.ttc"
RED = (220, 40, 40)


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except OSError:
        return ImageFont.load_default()


B_MODS = dict(J2="eRob80", J3="eRob80", J4="eRob70", J5="eRob80", J6="eRob70", J3_AT_ELBOW=False)
THIN_MODS = dict(J2="eRob80", J3="eRob80", J4="RMD-X4", J5="RMD-X4", J6="RMD-X4", J3_AT_ELBOW=True)


def grid_443(mods: dict, thin: bool):
    """데스커 길이(아래팔 + 윗팔 + 머리 옆 오프셋 = 443 mm) 격자. 머리를 J6 위(above) 또는 옆(beside)에."""
    layouts = []
    if thin:
        layouts.append(dict(C=0.0, DZ=0.065, B=0.045, J5X=-0.08))
        layouts += [dict(C=c, DZ=0.0, B=0.04, J5X=0.08) for c in (0.05, 0.08, 0.11)]
    else:
        layouts.append(dict(C=0.0, DZ=0.09, B=0.06, J5X=-0.10))
        layouts += [dict(C=c, DZ=0.0, B=0.045, J5X=0.10) for c in (0.06, 0.09, 0.12)]
    for lay, by, h3, la, q3s in itertools.product(layouts, (0.24, 0.27, 0.30, 0.32), (0.20, 0.25, 0.30), (0.15, 0.18, 0.21, 0.24), (30, 50)):
        lp = round(0.443 - la - lay["C"], 3)
        if lp < 0.12:
            continue
        yield dict(V.DEFAULT, **mods, **lay, BY=by, H3=h3, LA=la, LP=lp), q3s


def grid_1140():
    """지금 팔(아래팔 0.21 + 윗팔 0.57 + 머리 옆 0.36 = 1.14 m) 근처. 모션데스크 없이(상승 0)."""
    for by, h3, b, c, j5x, lp in itertools.product((0.30, 0.32), (0.15, 0.175, 0.20, 0.225), (0.065, 0.075, 0.085, 0.095),
                                                   (0.36, 0.40, 0.44), (-0.075, -0.11), (0.57, 0.60)):
        yield dict(V.DEFAULT, **B_MODS, BY=by, H3=h3, LA=0.21, LP=lp, C=c, B=b, DZ=0.0, J5X=j5x), 55


def search(gen, wall_thr=None, targets=None, lift=None):
    best = None
    n = 0
    for p, q3s in gen:
        n += 1
        r = V.evaluate(p, q3s, wall_thr, targets, lift)
        if r and (best is None or r["score"] > best["score"]):
            best = r
    best["n"] = n
    return best


def shifted_targets(dy: float) -> dict:
    t = copy.deepcopy(V.TARGETS)
    t["lean_forward"]["center"] = list(np.array(t["lean_forward"]["center"]) + np.array([0, -dy, 0]))
    return t


# ------------------------------------------------------------------ 그림
def project(m, d, cam, P, W, H):
    cid = m.camera(cam).id
    R = d.cam_xmat[cid].reshape(3, 3)
    pc = R.T @ (np.asarray(P) - d.cam_xpos[cid])
    f = (H / 2) / math.tan(math.radians(m.cam_fovy[cid]) / 2)
    return W / 2 + f * pc[0] / -pc[2], H / 2 - f * pc[1] / -pc[2]


JOINT_GEOM = {"J1": "j1_hub", "J2": "j2_hub", "J3": "j3_housing", "J4": "head_post_geom", "J5": "j5_housing"}


def problems(r: dict) -> list[tuple[str, str]]:
    """(geom 이름, 라벨) 목록."""
    out = []
    for g, w in r["wall_all"].items():
        if w < r["wall_thr"]:
            out.append((g, f"벽 {w:.0f}mm"))
    if r["desk"] < 50:
        out.append((r["desk_geom"], f"책상 {r['desk']:.0f}mm"))
    for a, b, dist in r["contacts"]:
        g = a if a in r["wall_all"] else b  # 팔 쪽 부품에 표시(모니터·책상은 칠하지 않음)
        if g in r["wall_all"]:
            out.append((g, f"접촉 {dist:.0f}mm"))
    if r["self"] < 5 and not r["contacts"]:
        out.append(("lift_bar_top", f"자기 여유 {r['self']:.0f}mm"))
    for j, ex in r["jex"].items():
        if ex > 0:
            out.append((JOINT_GEOM[j], f"{j} 한도 +{ex:.0f}°"))
    merged = {}
    for g, lab in out:  # 같은 부품 라벨은 한 줄로
        if lab not in merged.setdefault(g, []):
            merged[g].append(lab)
    return [(g, " · ".join(ls[:2])) for g, ls in merged.items()]


def set_state(m, d, key, q):
    kid = m.key(key).id
    d.qpos[:] = A.q7(q)
    d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3)
    d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)


def render_pose(m, d, rend, key, r, targets, W=640, H=420):
    set_state(m, d, key, r["q"])
    # 사용자 대역의 키프레임 자세는 바뀐 화면 목표와 무관하게 그대로
    probs = problems(r)
    rgba0 = m.geom_rgba.copy()
    mat0 = m.geom_matid.copy()
    bad = {g for g, _ in probs}
    for g in bad:
        gid = m.geom(g).id
        m.geom_matid[gid] = -1
        m.geom_rgba[gid] = [0.9, 0.1, 0.1, 1]
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    opt.sitegroup[:] = 0
    tiles = []
    desk = 0.72 + float(d.xpos[m.body("desk").id][2])
    for cam in ("cmp_top", "cmp_side"):
        rend.update_scene(d, cam, scene_option=opt)
        im = Image.fromarray(rend.render())
        dr = ImageDraw.Draw(im)
        # 벽 여유 한계선
        yl = A.WALL_Y - r["wall_thr"] / 1000
        if cam == "cmp_top":
            a = project(m, d, cam, [-0.6, yl, desk], W, H)
            b = project(m, d, cam, [0.6, yl, desk], W, H)
        else:
            a = project(m, d, cam, [0.6, yl, desk], W, H)
            b = project(m, d, cam, [0.6, yl, desk + 1.0], W, H)
        for t in np.linspace(0, 1, 30)[::2]:
            p0 = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            p1 = (a[0] + (b[0] - a[0]) * (t + 1 / 30), a[1] + (b[1] - a[1]) * (t + 1 / 30))
            dr.line([p0, p1], fill=(230, 120, 40), width=2)
        for g, lab in probs:
            if not lab:
                continue
            u, v = project(m, d, cam, d.geom_xpos[m.geom(g).id], W, H)
            dr.ellipse([u - 14, v - 14, u + 14, v + 14], outline=RED, width=3)
            dr.rectangle([u + 14, v - 22, u + 14 + 9 * len(lab) + 8, v - 2], fill=(255, 255, 255))
            dr.text((u + 18, v - 22), lab, fill=RED, font=font(15))
        title = f"{POSE_KO[key]} · {'위' if cam == 'cmp_top' else '옆'}"
        dr.rectangle([0, 0, W, 26], fill=(245, 245, 245))
        ok = r["score"] >= 0
        dr.text((8, 3), title, fill=(20, 20, 20), font=font(17))
        dr.text((W - 70, 3), "통과" if ok else "실패", fill=(30, 140, 60) if ok else RED, font=font(17))
        tiles.append(im)
    m.geom_rgba[:] = rgba0
    m.geom_matid[:] = mat0
    return tiles


def summary_lines(opt: dict) -> list[str]:
    r = opt["result"]
    p = r["p"]
    L = p["LA"] + p["LP"] + p["C"]
    lines = [f"안 {opt['n']} — {opt['title']}",
             f"팔 총길이(아래팔+윗팔+머리 옆) {L * 1000:.0f} mm · 기둥 y {p['BY']:.2f} · J3 축 책상 위 {p['H3'] * 1000:.0f} mm · 모듈 {opt['mods']}",
             f"모션데스크 서기 상승 {r['lift'] * 1000:.0f} mm" if r["lift"] > 0.001 else "모션데스크 필요 없음"]
    cells = []
    for k in V.POSES:
        x = r["res"][k]
        cells.append(f"{POSE_KO[k]} {'O' if x['score'] >= 0 else 'X'} 벽 {x['wall']:.0f}")
    lines.append(" · ".join(cells))
    return lines


def sheet(opt: dict, m, d, rend):
    W, H = 640, 420
    r = opt["result"]
    tiles = {k: render_pose(m, d, rend, k, r["res"][k], opt.get("targets")) for k in V.POSES}
    head = 120
    img = Image.new("RGB", (W * 5, H * 2 + head), (255, 255, 255))
    dr = ImageDraw.Draw(img)
    for i, line in enumerate(summary_lines(opt)):
        dr.text((16, 8 + i * 27), line, fill=(20, 20, 20) if i else (10, 10, 10), font=font(24 if i == 0 else 19))
    for c, k in enumerate(V.POSES):
        for rr, t in enumerate(tiles[k]):
            img.paste(t, (c * W, head + rr * H))
    return img, tiles


def gif(opt: dict, m, d, rend, path):
    r = opt["result"]
    seq = ["seated", "lean_forward", "reclined"]
    frames = []
    opt_v = mujoco.MjvOption()
    opt_v.geomgroup[:] = 1
    opt_v.geomgroup[2] = 0
    opt_v.sitegroup[:] = 0
    for a, b in zip(seq[:-1], seq[1:]):
        qa, qb = r["res"][a]["q"], r["res"][b]["q"]
        ka, kb = m.key(a).id, m.key(b).id
        for s in np.linspace(0, 1, 24):
            q = (1 - s) * qa + s * qb
            d.qpos[:] = A.q7(q)
            d.mocap_pos[:] = ((1 - s) * m.key_mpos[ka] + s * m.key_mpos[kb]).reshape(-1, 3)
            d.mocap_quat[:] = m.key_mquat[ka if s < 0.5 else kb].reshape(-1, 4)
            mujoco.mj_forward(m, d)
            rend.update_scene(d, "cmp_rear", scene_option=opt_v)
            im = Image.fromarray(rend.render())
            dr = ImageDraw.Draw(im)
            dr.rectangle([0, 0, 640, 28], fill=(245, 245, 245))
            dr.text((8, 4), f"안 {opt['n']}: {POSE_KO[a]} → {POSE_KO[b]} (관절 직선 보간, 뒷면 시점)", fill=(20, 20, 20), font=font(17))
            frames.append(im.convert("P", palette=Image.ADAPTIVE, colors=128))
        frames += [frames[-1]] * 8
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=60, loop=0, optimize=True)


def table_row(opt: dict) -> dict:
    r = opt["result"]
    p = r["p"]
    m = V.model(p, {"standing": r["lift"]})
    d = mujoco.MjData(m)
    fails = []
    pm_txt = []
    for k in V.POSES:
        x = r["res"][k]
        set_state(m, d, k, x["q"])
        pm = A.pose_metrics(m, d)
        pm_txt.append(f"{POSE_KO[k]} {pm['dist_m']:.3f} m")
        if not (0.50 <= pm["dist_m"] <= 0.70):
            fails.append(f"R-01 {POSE_KO[k]} {pm['dist_m']:.3f} m")
        if x["wall"] < x["wall_thr"]:
            fails.append(f"R-15 {POSE_KO[k]} 벽 {x['wall']:.0f} mm")
        elif x["wall"] < 80:
            fails.append(f"R-15 {POSE_KO[k]} 벽 {x['wall']:.0f} mm(60 mm 허용 시 통과)")
        if x["desk"] < 50:
            fails.append(f"R-10 {POSE_KO[k]} 책상 {x['desk']:.0f} mm")
        if x["self"] < 5 or x["contacts"]:
            fails.append(f"R-10 {POSE_KO[k]} 자기 충돌 {min([x['self']] + [c[2] for c in x['contacts']]):.0f} mm")
        for j, ex in x["jex"].items():
            if ex > 0:
                fails.append(f"{j} 한도 {POSE_KO[k]} +{ex:.0f}°")
    return {"n": opt["n"], "title": opt["title"], "L_mm": round((p["LA"] + p["LP"] + p["C"]) * 1000),
            "wall_min_mm": round(float(min(x["wall"] for x in r["res"].values()))),
            "lift_mm": round(r["lift"] * 1000), "mods": opt["mods"], "pass": bool(r["score"] >= 0), "score": round(float(r["score"]), 1), "fails": fails,
            "dist": pm_txt, "params": {k: (round(v, 4) if isinstance(v, float) else v) for k, v in p.items()},
            "q_deg": {k: np.round(np.degrees(r["res"][k]["q"]), 1).tolist() for k in V.POSES}, "grid_n": r["n"],
            "extra": opt.get("extra", "")}


def main():
    opts = []
    print("안 2: 1,140 mm + B안 모듈")
    opts.append({"n": 2, "title": "지금 1,140 mm 팔 + B안 모듈", "mods": "J1·J2·J3·J5 eRob80, J4·J6 eRob70",
                 "result": search(grid_1140(), lift=0.0)})
    print("안 1: 443 mm + 얇은 손목")
    opts.append({"n": 1, "title": "443 mm + 얇은 손목 모듈(J4~J6 RMD-X4, J3은 팔꿈치)", "mods": "J1·J2·J3 eRob80, J4·J5·J6 RMD-X4-P36",
                 "result": search(grid_443(THIN_MODS, True))})
    print("안 3: 443 mm + 숙이기 벽 60 mm")
    opts.append({"n": 3, "title": "443 mm + B안 모듈, 숙이기만 벽 여유 60 mm", "mods": "J1·J2·J3·J5 eRob80, J4·J6 eRob70",
                 "result": search(grid_443(B_MODS, False), wall_thr={"lean_forward": 60.0})})
    print("안 4: 443 mm + 숙이기 화면 당김")
    best4 = None
    for dy in (0.0, 0.04, 0.08, 0.12, 0.16, 0.20):
        t = shifted_targets(dy)
        r = search(grid_443(B_MODS, False), targets=t)
        print(f"   당김 {dy * 1000:.0f} mm → 여유 {r['score']:.1f}")
        if best4 is None or r["score"] > best4[1]["score"] or (best4[1]["score"] < 0 <= r["score"]):
            best4 = (dy, r, t)
        if r["score"] >= 0:
            break
    dy, r4, t4 = best4
    opts.append({"n": 4, "title": f"443 mm + B안 모듈, 숙이기 화면 사용자 쪽으로 {dy * 1000:.0f} mm 당김", "mods": "J1·J2·J3·J5 eRob80, J4·J6 eRob70",
                 "result": r4, "targets": t4, "extra": f"당김 {dy * 1000:.0f} mm"})
    opts.sort(key=lambda o: o["n"])

    rows = []
    lean_tiles = {}
    for o in opts:
        r = o["result"]
        m = V.model(r["p"], {"standing": r["lift"]})
        if o["n"] == 4:  # 바뀐 숙이기 화면 목표는 판정에만 쓰고, 사람 대역은 같은 키프레임
            pass
        d = mujoco.MjData(m)
        rend = mujoco.Renderer(m, 420, 640)
        img, tiles = sheet(o, m, d, rend)
        img.save(OUT / f"option_{o['n']}.png")
        lean_tiles[o["n"]] = tiles["lean_forward"]
        gif(o, m, d, rend, OUT / f"option_{o['n']}_seq.gif")
        rend.close()
        rows.append(table_row(o))
        print(o["n"], "점수", round(r["score"], 1), "통과" if r["score"] >= 0 else "실패")
    # 숙이기 비교
    W, H = 640, 420
    img = Image.new("RGB", (W * 4, H * 2 + 70), (255, 255, 255))
    dr = ImageDraw.Draw(img)
    dr.text((16, 10), "숙이기 자세 비교 (위: 위에서, 아래: 옆에서) · 주황 점선 = 벽 여유 한계 · 빨강 = 문제 부위", fill=(10, 10, 10), font=font(24))
    for i, o in enumerate(opts):
        row = next(x for x in rows if x["n"] == o["n"])
        dr.text((i * W + 12, 42), f"안 {o['n']}: 팔 {row['L_mm']} mm · 벽 최소 {row['wall_min_mm']} mm · {'통과' if row['pass'] else '실패'}",
                fill=(30, 140, 60) if row["pass"] else RED, font=font(19))
        for rr, t in enumerate(lean_tiles[o["n"]]):
            img.paste(t, (i * W, 70 + rr * H))
    img.save(OUT / "lean_compare.png")
    json.dump(rows, open(OUT / "compare_results.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for row in rows:
        print(json.dumps({k: row[k] for k in ("n", "L_mm", "wall_min_mm", "lift_mm", "pass", "fails")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
