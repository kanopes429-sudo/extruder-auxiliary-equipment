import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib import font_manager
for f in font_manager.findSystemFonts():
    if "NotoSansCJK-Regular" in f:
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = "Noto Sans CJK JP"

KIND = {"감지": "#DDEBFF", "판단": "#ECECFF", "행동": "#E3F5E1", "안전": "#FFE3E3", "운영": "#F1F1F1"}
EDGE = {"감지": "#4A7BD0", "판단": "#9370DB", "행동": "#4C9A4C", "안전": "#D04A4A", "운영": "#888888"}

F = {
 "F-01": ("다음 판 정하기", "판단", "R-01"), "F-02": ("판 위치 확인", "감지", "R-01"),
 "F-03": ("판으로 다가가기", "행동", "R-03"), "F-04": ("갈고리로 잡기", "행동", "R-01·02"),
 "F-05": ("체결 확인", "감지", "R-02·06"), "F-06": ("해체 가능 알리기", "판단", "R-06"),
 "F-07": ("붙잡고 기다리며\n처짐 감시", "감지", "R-07·08"), "F-08": ("곧게 빼내기", "행동", "R-09·15"),
 "F-09": ("걸림·과부하 판정", "판단", "R-09·15"), "F-10": ("기울여 자리 잡기", "행동", "R-02"),
 "F-11": ("바닥 장애물 확인", "감지", "R-12"), "F-12": ("낮게 옮기기", "행동", "R-02·03·10"),
 "F-13": ("내려놓고 풀기", "행동", "R-01"), "F-14": ("결과 확인", "감지", "R-01·02"),
 "F-15": ("작업자 거리 감시\n감속·정지", "안전", "R-04·05"), "F-16": ("충돌 감지 정지", "안전", "R-14"),
 "F-17": ("안전 순서 잠금", "안전", "R-06·07·12·13"), "F-18": ("후퇴·홈 (요청 시)", "행동", "R-13"),
 "F-19": ("상태 표시·\n버튼 처리", "운영", "R-16"), "F-20": ("결과 기록", "운영", "R-11"),
}
W, H = 15, 9
WB = 14.0
pos = {}
rows = [["F-01", "F-02", "F-03", "F-04", "F-05"], ["F-06", "F-07", "F-08", "F-09", "F-10"], ["F-11", "F-12", "F-13", "F-14"]]
ys = [78, 55, 32]
for r, ids in enumerate(rows):
    for i, k in enumerate(ids):
        pos[k] = (4 + i * 19, ys[r])
for i, k in enumerate(["F-15", "F-16", "F-17", "F-18", "F-19", "F-20"]):
    pos[k] = (4.5 + i * 15.4, 7.5)

fig, ax = plt.subplots(figsize=(14, 12))
ax.set_xlim(0, 100); ax.set_ylim(0, 92); ax.axis("off")

def draw(k):
    x, y = pos[k]; name, kind, req = F[k]
    w = WB if k in ("F-15", "F-16", "F-17", "F-18", "F-19", "F-20") else W
    ax.add_patch(FancyBboxPatch((x, y - H / 2), w, H, boxstyle="round,pad=0.02,rounding_size=0.8",
                                fc=KIND[kind], ec=EDGE[kind], lw=1.5))
    ax.text(x + w / 2, y + 1.6, f"{k}  {name}" if "\n" not in name else f"{k}\n{name}", ha="center", va="center",
            fontsize=9.5, fontweight="bold", linespacing=1.2)
    ax.text(x + w / 2, y - 3.1, f"{kind} · {req}", ha="center", va="center", fontsize=8.5, color="#444444")

def arr(p, q, style="-", color="#333333", rad=0.0, lw=1.3):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=13, lw=lw, color=color,
                                 linestyle=style, connectionstyle=f"arc3,rad={rad}"))

for k in F: draw(k)
# 순서 화살표
seq = [k for r in rows for k in r]
for a, b in zip(seq, seq[1:]):
    (xa, ya), (xb, yb) = pos[a], pos[b]
    if ya == yb:
        arr((xa + W, ya), (xb, yb))
    else:   # 줄바꿈
        my = ya - 15.2
        ax.plot([xa + W, xa + W + 2, xa + W + 2, xb + W / 2], [ya, ya, my, my], color="#333333", lw=1.3)
        arr((xb + W / 2, my), (xb + W / 2, yb + H / 2))
# 남은 판이 있으면 F-01
x14, y14 = pos["F-14"]; x1, y1 = pos["F-01"]
ax.plot([x14 + W, x14 + W + 2, x14 + W + 2, 1.5, 1.5], [y14, y14, 18.3, 18.3, y1], color="#4B3F8F", lw=1.3)
arr((1.5, y1), (x1, y1), color="#4B3F8F")
ax.text(x14 + W + 3, 24, "남은 판 있음 → F-01 / 없으면 끝", fontsize=9, color="#4B3F8F", ha="left")

# 실패 표시: 상자 아래 노란 꼬리표
fails = {"F-05": "체결 안 됨 → 풀고 후퇴\n→ 정지·알림",
         "F-07": "처짐 5mm 초과 → 정지·알림",
         "F-09": "걸림·힘 초과 → 당기기 멈춤\n→ 정지·알림",
         "F-11": "장애물 있음 → 정지·알림\n(없어지면 자동 재개)"}
for k, lab in fails.items():
    x, y = pos[k]
    n = lab.count("\n") + 1
    hh = 2.6 * n + 0.8
    ty = y - H / 2 - 1.2 - hh
    ax.add_patch(FancyBboxPatch((x + 0.5, ty), W - 1, hh, boxstyle="round,pad=0.02,rounding_size=0.5",
                                fc="#FFF5AD", ec="#C9A400", lw=1.1, ls="--"))
    ax.text(x + W / 2, ty + hh / 2, lab, ha="center", va="center", fontsize=8, color="#6B5600", linespacing=1.25)
# 항상 도는 기능
ax.add_patch(plt.Rectangle((3, 1), 95, 15, fc="none", ec="#BBBBBB", ls=":", lw=1.2))
ax.text(4, 14.2, "늘 함께 도는 기능 (F-18은 버튼을 누를 때만)", fontsize=9.5, color="#555555")
# 범례
lx = 4
for kind in KIND:
    ax.add_patch(FancyBboxPatch((lx, 87), 3, 2.4, boxstyle="round,pad=0.02,rounding_size=0.3", fc=KIND[kind], ec=EDGE[kind]))
    ax.text(lx + 3.8, 88.2, kind, fontsize=9, va="center"); lx += 11
ax.plot([62, 68], [88.2, 88.2], color="#333333"); ax.text(69, 88.2, "순서", fontsize=9, va="center")
ax.add_patch(FancyBboxPatch((76, 87), 3, 2.4, boxstyle="round,pad=0.02,rounding_size=0.3", fc="#FFF5AD", ec="#C9A400", ls="--")); ax.text(80, 88.2, "실패했을 때 대응", fontsize=9, va="center")
fig.savefig("/tmp/fig/functions.png", dpi=130, bbox_inches="tight", facecolor="white")
print("ok")
