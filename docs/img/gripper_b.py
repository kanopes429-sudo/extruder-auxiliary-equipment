"""ㄷ자 틀 집게(v2) 그림: 앞에서 본 모양, 옆에서 본 모양. 치수는 scripts/build_scene.py 의 v2 값.

    uv run python docs/img/gripper_b.py      → docs/img/gripper_b.png
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle

for name in ("Malgun Gothic", "NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP", "AppleGothic"):
    if any(name in f.name for f in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = name
        break
plt.rcParams["axes.unicode_minus"] = False

# 치수 (mm) — build_scene.py v2
W, H = 300, 200            # 판 폭, 높이
POST, BEAM, GAP = 100, 20, 30
DEP, FRONT, AW = 4.5, 25, 15
LIP, PAD_GAP = 20, 6
T = 40                     # 그림의 판 두께 (P1)

PLATE, GRIP, PAD, BOLT, HOLE = "#e8a33d", "#5a5a5a", "#c83232", "#222222", "#5a3d22"
fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 6.2), gridspec_kw=dict(width_ratios=[1.35, 1]))

# ---- 앞에서 본 모양 (금형 쪽을 바라봄) ----
top = H / 2
a1.add_patch(Rectangle((-W / 2, -H / 2), W, H, fc=PLATE, ec="0.3"))
a1.add_patch(Rectangle((-50, -30), 100, 60, fc=HOLE, ec="none"))
for u, v in [(-120, -70), (120, -70), (-120, 70), (120, 70), (0, -85), (0, 85), (-135, 0), (135, 0), (-75, 0), (75, 0)]:
    a1.add_patch(plt.Circle((u, v), 9, fc=BOLT))
ay = W / 2 + PAD_GAP
z_post0 = top + GAP + BEAM
a1.add_patch(Rectangle((-20, z_post0), 40, POST, fc=GRIP, ec="0.2"))
a1.add_patch(Rectangle((-(ay + AW), top + GAP), 2 * (ay + AW), BEAM, fc=GRIP, ec="0.2"))
for s in (-1, 1):
    x0 = ay if s > 0 else -(ay + AW)
    a1.add_patch(Rectangle((x0, -H / 2 - 11), AW, top + GAP + H / 2 + 11, fc=GRIP, ec="0.2"))
    lx0 = W / 2 - LIP if s > 0 else -(ay + AW)
    a1.add_patch(Rectangle((lx0, -H / 2 - 11), (ay + AW) - (W / 2 - LIP), 10, fc=GRIP, ec="0.2"))
    px0 = W / 2 + 2 if s > 0 else -(W / 2 + 6)
    a1.add_patch(Rectangle((px0, -60), 4, 120, fc=PAD))
a1.text(0, z_post0 + POST + 12, "UR20 손목 끝", ha="center", fontsize=10)
a1.annotate("", (-W / 2, -H / 2 - 40), (W / 2, -H / 2 - 40), arrowprops=dict(arrowstyle="<->"))
a1.text(0, -H / 2 - 55, "판 폭 300", ha="center", fontsize=9)
a1.annotate("", (ay + AW + 25, top), (ay + AW + 25, top + GAP), arrowprops=dict(arrowstyle="<->"))
a1.text(ay + AW + 32, top + GAP / 2, "위 여유 30", va="center", fontsize=9)
a1.annotate("", (ay + AW + 25, z_post0), (ay + AW + 25, z_post0 + POST), arrowprops=dict(arrowstyle="<->"))
a1.text(ay + AW + 32, z_post0 + POST / 2, "기둥 100", va="center", fontsize=9)
a1.annotate("밑면 턱 (판 아래 20 받침)", (W / 2 - 8, -H / 2 - 6), (40, -H / 2 - 85), fontsize=9,
            arrowprops=dict(arrowstyle="->", color="0.3"))
a1.annotate("조이는 패드", (W / 2 + 4, -40), (W / 2 + 30, -120), fontsize=9, color=PAD,
            arrowprops=dict(arrowstyle="->", color=PAD))
a1.annotate("볼트 머리 10개", (-120, 70), (-250, 175), fontsize=9, arrowprops=dict(arrowstyle="->", color="0.3"))
a1.text(0, 0, "유로", ha="center", va="center", color="white", fontsize=9)
a1.set_title("앞에서 본 모양 (냉각수조 쪽에서 금형을 봄)", fontsize=11)
a1.set_xlim(-260, 300)
a1.set_ylim(-200, 300)
a1.set_aspect("equal")
a1.axis("off")

# ---- 옆에서 본 모양 (x: 금형 ← → 냉각수조) ----
a2.add_patch(Rectangle((-T - 120, -H / 2), 120, H, fc="#c9c9c9", ec="0.4"))
a2.text(-T - 60, 0, "뒤 판들\n(P2~)", ha="center", va="center", fontsize=9)
a2.add_patch(Rectangle((-T, -H / 2), T, H, fc=PLATE, ec="0.3"))
a2.text(-T / 2, 0, "P1", ha="center", va="center", fontsize=10)
a2.add_patch(Rectangle((-20, top + GAP), 40, BEAM, fc=GRIP, ec="0.2"))
a2.add_patch(Rectangle((-20, z_post0), 40, POST, fc=GRIP, ec="0.2"))
a2.add_patch(Rectangle((-DEP, -H / 2 - 11), DEP + FRONT, top + GAP + H / 2 + 11, fc=GRIP, ec="0.2", alpha=0.85))
for u in (-70, 70):
    a2.plot([0, 130], [u, u], color="#3c78d8", lw=6, alpha=0.35, solid_capstyle="butt")
a2.text(135, -70, "볼트 빼낼 공간\n(볼트 길이 + 5cm)", fontsize=9, va="center", color="#3c78d8")
a2.axvline(350 - 0, color="#9fc5e8", lw=8)
a2.text(352, -H / 2 - 30, "냉각수조 (틈 350)", fontsize=9, ha="right")
a2.annotate("", (-DEP, -H / 2 - 40), (FRONT, -H / 2 - 40), arrowprops=dict(arrowstyle="<->"))
a2.text(FRONT / 2 - 2, -H / 2 - 58, "팔: 앞면 뒤 4.5 + 앞 25", ha="center", fontsize=9)
a2.text(-T / 2, top + 6, "앞면", fontsize=8, ha="left")
a2.annotate("좌우 팔 (판 옆에 있음,\n옆에서 보면 겹쳐 보임)", (FRONT, -20), (60, 150), fontsize=9,
            arrowprops=dict(arrowstyle="->", color="0.3"))
a2.annotate("위 가로대·기둥", (20, top + GAP + 10), (60, 230), fontsize=9, arrowprops=dict(arrowstyle="->", color="0.3"))
a2.set_title("옆에서 본 모양", fontsize=11)
a2.set_xlim(-200, 380)
a2.set_ylim(-200, 300)
a2.set_aspect("equal")
a2.axis("off")

fig.suptitle("ㄷ자 틀 집게 (v2): 판의 위·좌우·아래 가장자리만 감싸고 앞면(볼트)·뒷면·유로에는 닿지 않음  · 단위 mm",
             fontsize=12, y=0.99)
fig.tight_layout(rect=(0, 0, 1, 0.94))
out = Path(__file__).with_suffix(".png")
fig.savefig(out, dpi=110)
print("저장:", out)
