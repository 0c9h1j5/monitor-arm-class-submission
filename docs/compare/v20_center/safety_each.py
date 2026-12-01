"""sim_safety 시나리오를 하나씩(앞 시나리오가 역기구학으로 죽어도 다음 것 진행)."""
import traceback, sim_safety as S
sim = S.Sim(video=False)
for title, fn in (("1. 피벗", S.sc_pivot), ("2. 하강·컵(ToF)", S.sc_tof_mug), ("3. 하강·스피커", S.sc_speaker), ("3-2. 상자", S.sc_boxes),
                  ("4. 뒷벽·케이블", S.sc_rear), ("5. 토크 이상", S.sc_torque), ("6. 서기→기대 눕기", S.sc_stand2rec),
                  ("7. 저장 위치", S.sc_preset), ("8. 정지 버튼", S.sc_stop)):
    print(f"\n[{title}]", flush=True)
    try:
        out = fn(sim)
        for rid, text, ok in out[1]:
            print(f"  {'PASS' if ok else 'FAIL'} {rid:9s} {text}")
    except Exception as e:
        tb = traceback.extract_tb(e.__traceback__)
        print(f"  ERROR 시나리오 준비·실행 실패: {type(e).__name__}: {e} @ {tb[-2].name if len(tb) > 1 else ''}/{tb[-1].name}:{tb[-1].lineno}")
