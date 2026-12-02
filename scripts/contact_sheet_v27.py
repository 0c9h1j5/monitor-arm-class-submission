"""docs/blender/v27 렌더 다섯 자세를 한 장에(3/4 뒤쪽 옆 · 옆 두 장). 실행: uv run --with pillow python scripts/contact_sheet_v27.py"""
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

D = Path(__file__).resolve().parent.parent / "docs" / "blender" / "v27"
KEYS = [("seated", "앉기"), ("lean_forward", "숙이기(거북목 정지)"), ("reclined", "기대 눕기 (머리 +14°, 화면 +14°)"), ("standing", "서기"), ("portrait", "세로")]
FONT = ImageFont.truetype("/System/Library/Fonts/AppleSDGothicNeo.ttc", 30)


def sheet(prefix, out, title):
    W, H = 800, 500
    g = Image.new("RGB", (3 * W, 2 * H + 60), (255, 255, 255))
    dr = ImageDraw.Draw(g)
    dr.text((20, 12), title, font=FONT, fill=(20, 20, 20))
    for i, (k, lab) in enumerate(KEYS):
        im = Image.open(D / f"{prefix}_{k}.png").convert("RGB").resize((W, H))
        x, y = (i % 3) * W, 60 + (i // 3) * H
        g.paste(im, (x, y))
        dr.rectangle((x, y, x + W, y + 44), fill=(255, 255, 255))
        dr.text((x + 12, y + 6), lab, font=FONT, fill=(20, 20, 20))
    dr.text((2 * W + 20, 60 + H + 40), "v2.7 렌더(장면·판정은 v2.6과 같음)\n사람: MuJoCo 대역 치수에 맞춘 인체 메시\n기준 모니터 EIZO EV2720S\n손목 띄움 80 mm\n분홍: VESA 판 ToF 5개\n파랑: 베이스 앞면 카메라\n빨강: 시선선(머리 정면)\n뒷벽은 팔이 보이게 그리지 않음", font=FONT, fill=(40, 40, 40))
    g.save(D / out, optimize=True)
    print("saved", D / out)


sheet("pose", "contact_sheet.png", "다섯 자세 · 같은 3/4 뒤쪽 옆 시점")
sheet("side", "contact_sheet_side.png", "다섯 자세 · 같은 옆 시점(팔 쪽)")
