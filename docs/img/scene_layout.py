"""장면 배치도 2장: 전체 배치(scene_layout.png), 틈 확대(scene_gap.png). docs/scene.md 3장 값 기준."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch, Patch
from matplotlib import font_manager
for f in font_manager.findSystemFonts():
    if "NotoSansCJK-Regular" in f:
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = "Noto Sans CJK JP"

GAP, STACK = 0.10, 0.23
TH = [0.05, 0.05, 0.04, 0.01, 0.04, 0.04]          # P6 → P1
EXT = dict(fc="#D9D9D9", ec="#777777"); DOWN = dict(fc="#CFE3F3", ec="#4A7BAA")
DIE = dict(fc="#8C8C8C", ec="#444444"); PLATE = dict(fc="#E8A33D", ec="#9A5E10")
CART = dict(fc="#B8E0B0", ec="#3E8E3E"); ZONE = dict(fc="#FFF5C2", ec="#C9A400")
WORK = dict(fc="#FFD9C2", ec="#E07A3C"); GRIP = dict(fc="#555555", ec="#222222")
RED = "#C0392B"
BOX = dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85)

def rect(ax, x0, y0, w, h, st, lw=1.2, ls="-", z=1, alpha=1):
    ax.add_patch(Rectangle((x0, y0), w, h, fc=st["fc"], ec=st["ec"], lw=lw, ls=ls, zorder=z, alpha=alpha))
def arrow(ax, p, q, color=RED, lw=2.0, z=7, ms=16):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=ms, lw=lw, color=color, zorder=z))

def base(ax, skip_p1=False):
    for sgn in (1, -1):
        rect(ax, -3.2, sgn * 2.4 - 0.45, 3.0, 0.9, EXT)
        rect(ax, -0.2, sgn * 2.4 - 0.45, 4.5, 0.9, DOWN)
    rect(ax, -3.2, -0.45, 3.0, 0.9, EXT)
    rect(ax, -0.2, -0.2, 0.2, 0.4, DIE, z=2)
    x = 0.0
    for i, t in enumerate(TH):
        if not (skip_p1 and i == len(TH) - 1):
            rect(ax, x, -0.15, t, 0.30, PLATE, lw=0.8, z=3)
        x += t
    rect(ax, STACK + GAP, -0.40, 4.0, 0.80, DOWN)
    ax.add_patch(Rectangle((STACK, -0.40), GAP, 0.80, fc="#FF6B6B", ec="none", alpha=0.35, zorder=2))
    rect(ax, -0.20, -1.20, 0.80, 0.70, CART, z=3)
    ax.add_patch(Circle((0.20, -0.85), 0.09, fc="#3E8E3E", ec="#1F5A1F", zorder=4))
    zx0, zy0 = 0.65, -1.20
    rect(ax, zx0, zy0, 0.90, 0.70, ZONE, z=2)
    for c in range(4):
        for r in range(2):
            ax.add_patch(Rectangle((zx0 + c * 0.225 + 0.0125, zy0 + r * 0.35 + 0.025), 0.20, 0.30,
                                   fc="none", ec="#C9A400", lw=0.8, ls="--", zorder=3))

# ---------- 1. 전체 배치 ----------
fig, ax = plt.subplots(figsize=(15, 11.5))
base(ax)
rect(ax, -0.75, 1.00, 0.30, 0.40, WORK, z=4, alpha=0.5)
rect(ax, -0.05, 0.50, 0.30, 0.40, WORK, z=4)
arrow(ax, (-0.45, 1.15), (-0.07, 0.80), color="#E07A3C", lw=1.6)
T = dict(ha="center", va="center")
ax.text(-1.7, 2.4, "이웃 라인 B  압출기", fontsize=12, **T); ax.text(2.05, 2.4, "이웃 라인 B  하류 설비", fontsize=12, **T)
ax.text(-1.7, -2.4, "이웃 라인 A  압출기", fontsize=12, **T); ax.text(2.05, -2.4, "이웃 라인 A  하류 설비", fontsize=12, **T)
ax.text(-1.7, 0.0, "대상 압출기", fontsize=14, fontweight="bold", **T)
ax.text(2.6, 0.0, "대상 하류 설비 (냉각·사이징 …)", fontsize=14, fontweight="bold", **T)
ax.text(-1.7, 1.2, "통로 1.5 m  ·  작업자 쪽", fontsize=12, color="#555555", **T)
ax.text(-1.7, -1.2, "통로 1.5 m  ·  카트 쪽", fontsize=12, color="#555555", **T)
ax.text(0.20, -1.30, "카트 + 로봇", fontsize=11, ha="center", va="top", fontweight="bold", color="#2E6B2E")
ax.text(1.10, -1.30, "판 내려놓을 자리\n(통로 바닥 4 × 2칸)", fontsize=11, ha="center", va="top", fontweight="bold", color="#8A7000")
ax.text(0.10, 0.95, "작업자 (볼트 해체)", fontsize=11, ha="center", va="bottom")
ax.text(-0.60, 1.45, "대기", fontsize=10, ha="center", va="bottom", color="#888888")
ax.text(0.12, -0.20, "금형·판", fontsize=10, ha="center", va="top", bbox=BOX, zorder=8)
ax.annotate("금형 앞 틈", xy=(STACK + GAP / 2, 0.30), xytext=(0.75, 0.75), fontsize=11, color=RED,
            arrowprops=dict(arrowstyle="->", color=RED), zorder=8, bbox=BOX)
ax.add_patch(Circle((0.20, -0.85), 1.30, fc="none", ec="#3E8E3E", lw=1.2, ls=":", zorder=5))
ax.text(-1.05, -1.75, "팔이 닿는 수평 거리 약 1.3m (참고)", fontsize=10, color="#3E8E3E", ha="center", bbox=BOX, zorder=8)
arrow(ax, (0.28, -0.05), (0.28, -0.55))
arrow(ax, (0.30, -0.60), (0.85, -0.68))
ax.text(0.05, -0.38, "② 옆으로 꺼냄", fontsize=11, color=RED, ha="right", bbox=BOX, zorder=8)
ax.text(0.92, -0.42, "③ 통로 바닥으로", fontsize=11, color=RED, ha="left", bbox=BOX, zorder=8)
ax.set_xlim(-3.4, 4.5); ax.set_ylim(-3.0, 3.0); ax.set_aspect("equal")
ax.set_xlabel("x (m)    라인 방향 ▶", fontsize=12); ax.set_ylabel("y (m)", fontsize=12)
ax.tick_params(labelsize=10); ax.grid(True, color="#EEEEEE", lw=0.6); ax.set_axisbelow(True)
ax.set_title("현장 배치 — 위에서 본 그림 (오른쪽 통로에 카트를 세운 경우)", fontsize=15, fontweight="bold", loc="left", pad=12)
handles = [Patch(fc=s["fc"], ec=s["ec"], label=l) for s, l in
           [(EXT, "압출기"), (DOWN, "하류 설비"), (DIE, "금형 몸체"), (PLATE, "금형 판 P1~P6"),
            (dict(fc="#FFB5B5", ec="#FF6B6B"), "금형 앞 틈 (변수, 기본 0.10m)"), (CART, "카트 + 로봇"),
            (ZONE, "판 내려놓을 자리"), (WORK, "작업자")]]
fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=11, frameon=False, bbox_to_anchor=(0.5, 0.01))
fig.text(0.5, 0.075, "판 경로: ① 틈 안에서 15mm 곧게 빼냄(아래 확대 그림) → ② 옆(카트 쪽 통로)으로 꺼냄 → ③ 기울여 자리 잡은 뒤 통로 바닥 자리로 옮김.   "
         "카트가 왼쪽 통로에 서면 카트·자리는 y가 반대(+)이고 작업자는 오른쪽 통로를 쓴다.",
         ha="center", fontsize=10.5, color="#444444", wrap=True)
fig.subplots_adjust(left=0.06, right=0.98, top=0.95, bottom=0.14)
fig.savefig("/tmp/fig/scene_layout.png", dpi=110, facecolor="white")

# ---------- 2. 틈 확대 ----------
fig, az = plt.subplots(figsize=(11, 10))
base(az, skip_p1=True)
pulled = STACK - 0.04 + 0.015
rect(az, STACK - 0.04, -0.15, 0.04, 0.30, dict(fc="none", ec="#9A5E10"), lw=1.0, ls=":", z=5)
rect(az, pulled, -0.15, 0.04, 0.30, dict(fc="#F3C77F", ec=RED), lw=1.6, z=5)
bx = STACK + 0.015
rect(az, bx, -0.15, 0.01, 0.30, GRIP, z=6)
for yy in (0.15, -0.17):
    rect(az, bx - 0.045, yy, 0.055, 0.02, GRIP, z=6)
rect(az, bx - 0.045, -0.62, 0.035, 0.45, dict(fc="#888888", ec="#222222"), z=6)
T = dict(fontsize=12, bbox=BOX, zorder=9)
az.annotate("받침판 (판 앞면에 닿음)", xy=(bx + 0.005, 0.08), xytext=(0.40, 0.30), arrowprops=dict(arrowstyle="->"), **T)
az.annotate("갈고리 팔 (판 양옆)", xy=(bx - 0.02, 0.16), xytext=(-0.18, 0.33), arrowprops=dict(arrowstyle="->"), **T)
az.annotate("집게 연결부\n(통로 쪽으로 뺀 L자, 로봇 손목으로)", xy=(bx - 0.03, -0.55), xytext=(0.36, -0.62),
            arrowprops=dict(arrowstyle="->"), **T)
az.annotate("빼낸 P1 (원래 자리에서 15mm 앞)", xy=(pulled + 0.02, -0.12), xytext=(0.36, -0.30), arrowprops=dict(arrowstyle="->", color=RED),
            color=RED, **{k: v for k, v in T.items()})
az.text(0.10, -0.18, "P6 … P2\n(금형 몸체 쪽 → 앞쪽)", ha="center", va="top", fontsize=11, bbox=BOX, zorder=9)
az.text(-0.10, 0.0, "금형\n몸체", ha="center", va="center", fontsize=11, color="white", zorder=9)
az.text(0.55, 0.05, "하류 설비", ha="center", va="center", fontsize=14, zorder=9)
az.text(-0.225, 0.20, "압출기", ha="center", va="center", fontsize=11, rotation=90, zorder=9)
az.text(0.20, -0.72, "카트 + 로봇", ha="center", va="center", fontsize=12, color="#2E6B2E", zorder=9)
az.annotate("", xy=(STACK, 0.24), xytext=(STACK + GAP, 0.24), arrowprops=dict(arrowstyle="<->", color=RED, lw=1.6), zorder=9)
az.text(STACK + GAP / 2, 0.26, f"틈 {GAP:.2f}m\n(장면 변수)", ha="center", va="bottom", fontsize=12, color=RED, bbox=BOX, zorder=9)
arrow(az, (STACK - 0.035, 0.20), (STACK - 0.035 + 0.03, 0.20), lw=1.8, ms=14)
az.text(STACK - 0.04, 0.205, "① 15mm", ha="right", va="center", fontsize=12, color=RED, bbox=BOX, zorder=9)
arrow(az, (STACK + 0.07, -0.05), (STACK + 0.07, -0.48), lw=2.2)
az.text(STACK + 0.085, -0.43, "② 옆으로 꺼냄", fontsize=12, color=RED, bbox=BOX, zorder=9)
az.set_xlim(-0.25, 0.75); az.set_ylim(-0.80, 0.42); az.set_aspect("equal")
az.set_xlabel("x (m)    라인 방향 ▶", fontsize=12); az.set_ylabel("y (m)", fontsize=12)
az.tick_params(labelsize=10); az.grid(True, color="#EEEEEE", lw=0.6); az.set_axisbelow(True)
az.set_title("금형 앞 틈 확대 — 슬림형 갈고리 집게로 판을 빼내 옆으로 꺼내기", fontsize=15, fontweight="bold", loc="left", pad=12)
fig.subplots_adjust(left=0.08, right=0.98, top=0.93, bottom=0.08)
fig.savefig("/tmp/fig/scene_gap.png", dpi=110, facecolor="white")
print("ok")
