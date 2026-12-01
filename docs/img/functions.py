"""기능 흐름도: 단계마다 감지 → 판단 → 행동."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib import font_manager
for f in font_manager.findSystemFonts():
    if "NotoSansCJK-Regular" in f:
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = "Noto Sans CJK JP"

FC = {"감지": "#DDEBFF", "판단": "#ECECFF", "행동": "#E3F5E1"}
EC = {"감지": "#4A7BD0", "판단": "#9370DB", "행동": "#4C9A4C"}

steps = [
    ("1. 측정·접근", [("F-01", "금형 세트 측정", "감지"), ("F-02", "잡기 계획\n(무게 추정·접근·쥐는 힘)", "판단"), ("F-03", "판으로 다가가기", "행동")],
     "추정 무게 초과 → 정지·알림"),
    ("2. 잡기·체결 확인", [("F-04", "갈고리로 잡기", "행동"), ("F-05", "체결 상태 감지", "감지"), ("F-06", "체결 판정", "판단"), ("F-07", "해체 가능 표시", "행동")],
     "체결 안 됨 → 풀고 후퇴·알림"),
    ("3. 볼트 해체·판 분리\n(사람 작업)", [("F-08", "하중·처짐 감지", "감지"), ("F-09", "하중·진행 판단", "판단"), ("F-10", "쥐는 힘 조정", "행동")],
     "무게 이상·처짐 초과\n→ 붙잡은 채 정지·알림"),
    ("4. 빼내기·기울이기", [("F-11", "곧게 빼내기", "행동"), ("F-12", "빼내기 상태 감지", "감지"), ("F-13", "빼내기 판정\n(정상·비스듬·남은 볼트)", "판단"), ("F-14", "빼내기 대응\n(기울이기·재시도·멈춤)", "행동")],
     "남은 볼트 → 힘 풀고\n붙잡은 채 정지·알림"),
    ("5. 이동", [("F-15", "바닥 장애물 감지", "감지"), ("F-16", "자리·경로 결정", "판단"), ("F-17", "낮게 옮기기", "행동")],
     "자리·경로 없음 → 정지·알림\n(치워지면 자동 재개)"),
    ("6. 내려놓기·해제", [("F-18", "내려놓고 풀기", "행동"), ("F-19", "결과 감지", "감지")], None),
    ("7. 복귀", [("F-20", "결과·다음 판 판단", "판단"), ("F-21", "복귀·종료", "행동")], "남은 판 있음 → 1단계\n없음 → 홈"),
]
always = [
    ("작업자 거리", [("F-22", "거리 감지", "감지"), ("F-23", "구역 판정", "판단"), ("F-24", "감속·정지", "행동")]),
    ("충돌", [("F-25", "접촉 힘 감지", "감지"), ("F-26", "충돌 판정", "판단"), ("F-27", "즉시 정지", "행동")]),
    ("버튼·표시", [("F-28", "버튼 입력 감지", "감지"), ("F-29", "진행 허용 판단\n(안전 순서 잠금)", "판단"), ("F-30", "후퇴·홈", "행동"), ("F-31", "상태 표시", "행동")]),
    ("기록", [("F-32", "결과 기록", "행동")]),
]

BW, BH, GAP = 13.0, 7.0, 4.0
X0, LBLW = 15.0, 14.0
RH = 11.0
fig_h_units = 10 + RH * len(steps) + 34
fig, ax = plt.subplots(figsize=(16, fig_h_units * 0.12))
ax.set_xlim(0, 120); ax.set_ylim(0, fig_h_units); ax.axis("off")

def box(x, y, fid, name, kind, w=BW):
    ax.add_patch(FancyBboxPatch((x, y - BH / 2), w, BH, boxstyle="round,pad=0.02,rounding_size=0.7",
                                fc=FC[kind], ec=EC[kind], lw=1.4))
    ax.text(x + w / 2, y + 1.9, f"{fid}  {kind}", ha="center", va="center", fontsize=8, color=EC[kind], fontweight="bold")
    ax.text(x + w / 2, y - 0.9, name, ha="center", va="center", fontsize=8.6, linespacing=1.15)

def arrow(p, q, color="#333333", style="-"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=11, lw=1.2, color=color, linestyle=style))

# 범례
y = fig_h_units - 3
lx = 2
for k in FC:
    ax.add_patch(FancyBboxPatch((lx, y - 1), 3, 2, boxstyle="round,pad=0.02,rounding_size=0.3", fc=FC[k], ec=EC[k]))
    ax.text(lx + 3.8, y, k, va="center", fontsize=9.5); lx += 11
ax.add_patch(FancyBboxPatch((lx, y - 1), 3, 2, boxstyle="round,pad=0.02,rounding_size=0.3", fc="#FFF5AD", ec="#C9A400", ls="--"))
ax.text(lx + 3.8, y, "실패했을 때 대응", va="center", fontsize=9.5)

ytop = fig_h_units - 11
first_pos, last_pos = [], []
for r, (label, fs, fail) in enumerate(steps):
    cy = ytop - r * RH
    if r % 2 == 0:
        ax.add_patch(plt.Rectangle((0.5, cy - RH / 2), 119, RH, fc="#F7F7FB", ec="none"))
    ax.text(1.5, cy, label, va="center", fontsize=9.5, fontweight="bold", linespacing=1.2)
    x = X0
    xs = []
    for fid, name, kind in fs:
        box(x, cy, fid, name, kind); xs.append(x); x += BW + GAP
    for a, b in zip(xs, xs[1:]):
        arrow((a + BW, cy), (b, cy))
    first_pos.append((xs[0], cy)); last_pos.append((xs[-1] + BW, cy))
    if fail:
        branch = label.startswith("7.")
        fx = 88
        n = fail.count("\n") + 1
        hh = 2.4 * n + 1.2
        ax.add_patch(FancyBboxPatch((fx, cy - hh / 2), 30, hh, boxstyle="round,pad=0.02,rounding_size=0.5",
                                    fc="#F1F1F1" if branch else "#FFF5AD", ec="#888888" if branch else "#C9A400", lw=1.1, ls="-" if branch else "--"))
        ax.text(fx + 15, cy, fail, ha="center", va="center", fontsize=8.3, color="#444444" if branch else "#6B5600", linespacing=1.25)
# 단계 사이 연결 (왼쪽 세로선)
for r in range(len(steps) - 1):
    (_, y1), (x2, y2) = first_pos[r], first_pos[r + 1]
    lx_, ly_ = last_pos[r]
    mid = y1 - RH / 2
    ax.plot([lx_, lx_ + 1.2, lx_ + 1.2, x2 + BW / 2], [ly_, ly_, mid, mid], color="#999999", lw=1.0)
    arrow((x2 + BW / 2, mid), (x2 + BW / 2, y2 + BH / 2), color="#999999")

# 늘 도는 기능
yb = ytop - len(steps) * RH - 1
ax.add_patch(plt.Rectangle((0.5, yb - 25), 119, 27, fc="none", ec="#BBBBBB", ls=":", lw=1.2))
ax.text(1.5, yb, "늘 함께 도는 기능 (F-30은 버튼을 누를 때만)", fontsize=9.5, color="#555555", va="center")
positions = [(2, yb - 7), (62, yb - 7), (2, yb - 18), (80, yb - 18)]
for (label, fs), (x0, cy) in zip(always, positions):
    ax.text(x0, cy + BH / 2 + 1.3, label, fontsize=9, fontweight="bold")
    x = x0; xs = []
    for fid, name, kind in fs:
        box(x, cy, fid, name, kind, w=12.5 if label != "버튼·표시" else 13.5); xs.append(x); x += (12.5 if label != "버튼·표시" else 13.5) + 3
    w = 12.5 if label != "버튼·표시" else 13.5
    for a, b in zip(xs, xs[1:]):
        arrow((a + w, cy), (b, cy))

fig.savefig("/tmp/fig/functions.png", dpi=130, bbox_inches="tight", facecolor="white")
print("ok")
