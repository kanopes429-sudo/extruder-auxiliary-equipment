"""장면 배치도 2장: 전체 배치(scene_layout.png), 틈 확대(scene_gap.png). docs/old_docs/day07/scene_day07.md 3장 값(v0.5, 장면 v2) 기준.

    uv run python docs/img/scene_layout.py
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch, Patch, Rectangle

for name in ("Malgun Gothic", "NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP", "AppleGothic"):
    if any(name in f.name for f in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = name
        break
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parent

GAP, STACK = 0.35, 0.23
TH = [0.05, 0.05, 0.04, 0.01, 0.04, 0.04]          # P6 → P1
ROBOT = (0.20, -0.85)
REACH = 1.90                                        # P3020 팔 길이 (참고, 작업 반경 1900mm)
EXT = dict(fc="#D9D9D9", ec="#777777"); DOWN = dict(fc="#CFE3F3", ec="#4A7BAA")
DIE = dict(fc="#8C8C8C", ec="#444444"); PLATE = dict(fc="#E8A33D", ec="#9A5E10")
CART = dict(fc="#B8E0B0", ec="#3E8E3E"); ZONE = dict(fc="#FFF5C2", ec="#C9A400")
WORK = dict(fc="#FFD9C2", ec="#E07A3C"); GRIP = dict(fc="#555555", ec="#222222")
RACK = dict(fc="#B9A58C", ec="#7A6548")
RED = "#C0392B"
BOX = dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85)
# 칸: D1~D4 통로 바깥쪽 줄(y -1.025), D5~D8 라인 쪽 줄(y -0.675), x 는 금형 쪽 → 먼 쪽
SLOT_X = [0.7625, 0.9875, 1.2125, 1.4375]
SLOT_Y = [-1.025, -0.675]
ORDER = {"D4": "P1", "D3": "P2", "D2": "P3", "D8": "P4", "D7": "P5", "D6": "P6"}


def rect(ax, x0, y0, w, h, st, lw=1.2, ls="-", z=1, alpha=1):
    ax.add_patch(Rectangle((x0, y0), w, h, fc=st["fc"], ec=st["ec"], lw=lw, ls=ls, zorder=z, alpha=alpha))


def arrow(ax, p, q, color=RED, lw=2.0, z=7, ms=16, rad=0.0):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=ms, lw=lw, color=color, zorder=z,
                                 connectionstyle=f"arc3,rad={rad}"))


def base(ax, skip_p1=False, slots_text=True):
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
    ax.add_patch(Rectangle((STACK, -0.40), GAP, 0.80, fc="#FF6B6B", ec="none", alpha=0.18, zorder=2))
    rect(ax, -0.20, -1.20, 0.80, 0.70, CART, z=3)
    ax.add_patch(Circle(ROBOT, 0.1225, fc="#3E8E3E", ec="#1F5A1F", zorder=4))
    rect(ax, 0.65, -1.20, 0.90, 0.70, ZONE, z=2)
    for c, sx in enumerate(SLOT_X):
        for r, sy in enumerate(SLOT_Y):
            nm = f"D{c + 1 + 4 * r}"
            used = nm in ORDER
            rect(ax, sx - 0.075, sy - 0.10, 0.10, 0.20, RACK if used else dict(fc="#EEEEEE", ec="#BBBBBB"), lw=0.8, z=3)
            if slots_text:
                lab = f"{nm}\n{ORDER[nm]}" if used else f"{nm}\n사용 안 함"
                ax.text(sx - 0.025, sy + (0.15 if r == 1 else -0.15), lab, ha="center", va="center", fontsize=9,
                        color="#5C4A00" if used else "#999999", zorder=6)


# ---------- 1. 전체 배치 ----------
fig, ax = plt.subplots(figsize=(15, 11.5))
base(ax, slots_text=False)
rect(ax, -0.75, 1.00, 0.30, 0.40, WORK, z=4, alpha=0.5)
rect(ax, 0.30, 0.05, 0.25, 0.35, WORK, z=4)                    # 볼트 풀 때: 틈 안 작업자 쪽
arrow(ax, (-0.45, 1.15), (0.33, 0.42), color="#E07A3C", lw=1.6)
T = dict(ha="center", va="center")
ax.text(-1.7, 2.4, "이웃 라인 B  압출기", fontsize=12, **T); ax.text(2.05, 2.4, "이웃 라인 B  냉각수조 …", fontsize=12, **T)
ax.text(-1.7, -2.4, "이웃 라인 A  압출기", fontsize=12, **T); ax.text(2.05, -2.4, "이웃 라인 A  냉각수조 …", fontsize=12, **T)
ax.text(-1.7, 0.0, "대상 압출기", fontsize=14, fontweight="bold", **T)
ax.text(2.6, 0.0, "대상 냉각수조 (하류 설비)", fontsize=14, fontweight="bold", **T)
ax.text(-1.7, 1.2, "통로 1.5 m  ·  작업자 쪽", fontsize=12, color="#555555", **T)
ax.text(-1.7, -1.2, "통로 1.5 m  ·  카트 쪽", fontsize=12, color="#555555", **T)
ax.text(0.10, -1.28, "카트 + 로봇 (P3020)", fontsize=11, ha="center", va="top", fontweight="bold", color="#2E6B2E")
ax.text(1.20, -1.50, "거치대 (판을 세워 놓음, 4 × 2칸)", fontsize=11, ha="center", va="top", fontweight="bold", color="#8A7000")
# 거치대 확대 (오른쪽 아래 빈 통로 자리에)
ins = ax.inset_axes([2.0, -1.90, 2.25, 1.40], transform=ax.transData)
base(ins, slots_text=True)
ins.set_xlim(0.60, 1.60); ins.set_ylim(-1.30, -0.40); ins.set_aspect("equal")
ins.set_xticks([]); ins.set_yticks([])
ins.set_title("거치대 확대: 칸 번호 / 놓는 판", fontsize=10)
ax.indicate_inset_zoom(ins, edgecolor="#8A7000")
ax.text(0.43, 0.45, "작업자\n(틈 안에서 볼트 해체)", fontsize=10, ha="center", va="bottom", bbox=BOX, zorder=8)
ax.text(-0.60, 1.45, "대기", fontsize=10, ha="center", va="bottom", color="#888888")
ax.text(0.12, -0.20, "금형·판", fontsize=10, ha="center", va="top", bbox=BOX, zorder=8)
ax.annotate(f"금형 앞 틈 {GAP:.2f}m", xy=(STACK + GAP / 2, -0.30), xytext=(1.05, -0.25), fontsize=11, color=RED,
            arrowprops=dict(arrowstyle="->", color=RED), zorder=8, bbox=BOX)
ax.add_patch(Circle(ROBOT, REACH, fc="none", ec="#3E8E3E", lw=1.2, ls=":", zorder=5))
ax.text(-1.25, -2.0, f"P3020 팔 길이 약 {REACH:.1f}m (참고)", fontsize=10, color="#3E8E3E", ha="center", bbox=BOX, zorder=8)
arrow(ax, (0.36, 0.0), (0.26, 0.0), lw=2.2)
ax.text(0.38, -0.06, "① 앞에서 다가가 잡음", fontsize=10, color=RED, ha="left", va="top", bbox=BOX, zorder=8)
arrow(ax, (0.30, -0.12), (1.30, -0.62), rad=0.25)
ax.text(0.95, -0.52, "② 빼내서 칸 위로\n(경로는 계산으로 정함)", fontsize=10, color=RED, ha="left", bbox=BOX, zorder=8)
ax.set_xlim(-3.4, 4.5); ax.set_ylim(-3.0, 3.0); ax.set_aspect("equal")
ax.set_xlabel("x (m)    라인 방향 ▶", fontsize=12); ax.set_ylabel("y (m)", fontsize=12)
ax.tick_params(labelsize=10); ax.grid(True, color="#EEEEEE", lw=0.6); ax.set_axisbelow(True)
ax.set_title("현장 배치 — 위에서 본 그림 (오른쪽 통로에 카트를 세운 경우, 장면 v2)", fontsize=15, fontweight="bold", loc="left", pad=12)
handles = [Patch(fc=s["fc"], ec=s["ec"], label=l) for s, l in
           [(EXT, "압출기"), (DOWN, "냉각수조 (하류 설비)"), (DIE, "금형 몸체"), (PLATE, "금형 판 P1~P6"),
            (dict(fc="#FFD0D0", ec="#FF6B6B"), f"금형 앞 틈 (기본 {GAP:.2f}m, 현장 0.30~0.60)"), (CART, "카트 + 로봇"),
            (RACK, "거치대 받침 (칸 번호 아래 = 놓는 판)"), (WORK, "작업자")]]
fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=11, frameon=False, bbox_to_anchor=(0.5, 0.01))
fig.text(0.5, 0.075, "판 순서: P1부터 꺼내 바깥쪽 줄의 먼 칸(D4)부터 채우고, 다음 줄도 먼 칸부터(D8 → D7 → D6). "
         "작업자는 꺼낸 순서대로 바깥쪽에서 가져간다. D1·D5는 카트에 붙어 있어 팔이 카트에 닿으므로 쓰지 않는다.",
         ha="center", fontsize=10.5, color="#444444", wrap=True)
fig.subplots_adjust(left=0.06, right=0.98, top=0.95, bottom=0.14)
fig.savefig(OUT / "scene_layout.png", dpi=110, facecolor="white")

# ---------- 2. 틈 확대 ----------
fig, az = plt.subplots(figsize=(12, 10))
base(az, skip_p1=True, slots_text=False)
pulled = STACK - 0.04 + 0.015
rect(az, STACK - 0.04, -0.15, 0.04, 0.30, dict(fc="none", ec="#9A5E10"), lw=1.0, ls=":", z=5)
rect(az, pulled, -0.15, 0.04, 0.30, dict(fc="#F3C77F", ec=RED), lw=1.6, z=5)
xf = pulled + 0.04                                   # 빼낸 P1 앞면
for s in (1, -1):                                    # 좌우 팔 (판 옆, 앞면 뒤 4.5mm ~ 앞 25mm)
    rect(az, xf - 0.0045, s * 0.1635 - 0.0075, 0.0295, 0.015, GRIP, z=6)
rect(az, xf - 0.02, -0.1785, 0.04, 0.357, dict(fc="#777777", ec="#222222"), z=6, alpha=0.55)   # 위 가로대(판 위)
az.add_patch(Circle((xf, 0.0), 0.03, fc="#3E8E3E", ec="#1F5A1F", zorder=7))                    # 기둥·손목(판 위)
for u in (-0.12, 0.12, 0.0, -0.135, 0.135, -0.075, 0.075):                                     # 볼트 빼낼 공간(위에서 보이는 것)
    az.plot([STACK + 0.001, STACK + 0.13], [u, u], color="#3c78d8", lw=3, alpha=0.25, zorder=4)
rect(az, STACK + 0.03, 0.0, GAP - 0.05, 0.60, dict(fc="#FFD9C2", ec="#E07A3C"), lw=1.0, ls="--", z=2, alpha=0.6)
T = dict(fontsize=12, bbox=BOX, zorder=9)
az.annotate("좌우 팔·패드 (판 옆면을 조임)", xy=(xf + 0.01, -0.165), xytext=(0.30, -0.45), arrowprops=dict(arrowstyle="->"), **T)
az.annotate("위 가로대·기둥 (판 위, 손목은 위쪽)", xy=(xf, 0.17), xytext=(-0.20, 0.36), arrowprops=dict(arrowstyle="->"), **T)
az.annotate("빼낸 P1 (15mm → 다음에 12cm 앞으로)", xy=(pulled + 0.02, -0.12), xytext=(0.30, -0.62),
            arrowprops=dict(arrowstyle="->", color=RED), color=RED, fontsize=12, bbox=BOX, zorder=9)
az.text(0.10, -0.18, "P6 … P2", ha="center", va="top", fontsize=11, bbox=BOX, zorder=9)
az.text(-0.10, 0.0, "금형\n몸체", ha="center", va="center", fontsize=11, color="white", zorder=9)
az.text(0.70, 0.05, "냉각수조", ha="center", va="center", fontsize=14, zorder=9)
az.text(0.40, 0.45, "작업자 영역\n(볼트를 푸는 동안\n로봇 금지)", ha="center", va="center", fontsize=11, color="#B0551E", zorder=9)
az.text(STACK + 0.14, 0.08, "볼트 빼낼 공간", fontsize=10, color="#3c78d8", zorder=9)
az.text(0.20, -0.72, "카트 + 로봇", ha="center", va="center", fontsize=12, color="#2E6B2E", zorder=9)
az.annotate("", xy=(STACK, -0.28), xytext=(STACK + GAP, -0.28), arrowprops=dict(arrowstyle="<->", color=RED, lw=1.6), zorder=9)
az.text(STACK + GAP / 2, -0.30, f"틈 {GAP:.2f}m", ha="center", va="top", fontsize=12, color=RED, bbox=BOX, zorder=9)
az.set_xlim(-0.25, 0.85); az.set_ylim(-0.80, 0.65); az.set_aspect("equal")
az.set_xlabel("x (m)    라인 방향 ▶", fontsize=12); az.set_ylabel("y (m)", fontsize=12)
az.tick_params(labelsize=10); az.grid(True, color="#EEEEEE", lw=0.6); az.set_axisbelow(True)
az.set_title("금형 앞 틈 확대 (위에서 봄) — ㄷ자 틀 집게로 판을 빼냄", fontsize=15, fontweight="bold", loc="left", pad=12)
fig.subplots_adjust(left=0.08, right=0.98, top=0.93, bottom=0.08)
fig.savefig(OUT / "scene_gap.png", dpi=110, facecolor="white")
print("저장:", OUT / "scene_layout.png", OUT / "scene_gap.png")
