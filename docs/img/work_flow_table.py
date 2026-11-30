import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib import font_manager

for f in font_manager.findSystemFonts():
    if "NotoSansCJK-Regular" in f:
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = "Noto Sans CJK JP"

MOD = dict(fc="#ECECFF", ec="#9370DB")      # 모듈 (기존 그림과 같은 색)
HUM = dict(fc="#FFE9D6", ec="#E08A3C")      # 작업자(사람)
NOTE = dict(fc="#FFF5AD", ec="#AAAA33")     # 조건 결과
WHO = {"로봇": MOD, "사람": HUM}

def box(ax, x, y, w, h, text, style, fs=10, bold=False):
    ax.add_patch(FancyBboxPatch((x, y - h / 2), w, h, boxstyle="round,pad=0.02,rounding_size=0.6",
                                fc=style["fc"], ec=style["ec"], lw=1.3))
    ax.text(x + w / 2, y, text, ha="center", va="center", fontsize=fs,
            fontweight="bold" if bold else "normal", linespacing=1.3)

def arrow(ax, x1, x2, y, label, fs=9):
    ax.add_patch(FancyArrowPatch((x1, y), (x2, y), arrowstyle="-|>", mutation_scale=12,
                                 lw=1.2, color="#333333"))
    if label:
        ax.text((x1 + x2) / 2, y + 1.4, label, ha="center", va="bottom", fontsize=fs,
                bbox=dict(fc="#EEEEEE", ec="none", pad=1.5))

HMI = dict(fc="#F1F1F1", ec="#888888")
def name_style(n):
    return HUM if n == "작업자" else (HMI if n == "표시·버튼" else MOD)

# 한 줄 = (상자 이름들, [(라벨, 방향)]) 방향 ">" 오른쪽, "<" 왼쪽
rows = [
    ("1. 접근", ["로봇"], [(["작업 순서 제어", "이동", "MuJoCo"], [("손끝 목표: 판 앞 잡기 위치", ">"), ("관절 명령", ">")])],
     "손 도착"),
    ("2. 잡기·\n체결 확인", ["로봇"], [(["작업 순서 제어", "집게"], [("조이기 (옆면·갈고리·받침판)", ">")]),
                               (["작업 순서 제어", "표시·버튼"], [("'볼트 해체 가능' 표시", ">")])],
     "체결 확인\n(갈고리 2개·받침판 접촉)\n안 되면 풀고 후퇴·알림"),
    ("3. 볼트 해체·\n판 분리", ["사람"], [(["감시", "작업 순서 제어", "표시·버튼"], [("판 처짐 mm (넘으면 정지·알림)", ">"), ("'분리 완료' (2초)", "<")])],
     "작업자 이탈 확인"),
    ("4. 빼내기·\n기울이기", ["로봇"], [(["작업 순서 제어", "이동"], [("축 방향 15mm + 당기는 힘 상한", ">")]),
                               (["작업 순서 제어", "이동"], [("로봇 쪽으로 5~10° 기울이기", ">")])],
     "15mm 빠짐 확인\n걸림·힘 초과면\n멈추고 힘 풂·알림"),
    ("5. 이동", ["로봇"], [(["작업 순서 제어", "이동"], [("손끝 목표 + 속도 상한 (바닥 위 10cm 이하)", ">")])],
     "구역 도착, 장애물 없음\n(있으면 정지·알림)"),
    ("6. 내려놓기·\n해제", ["로봇"], [(["작업 순서 제어", "이동"], [("손끝 목표: 바닥 구역", ">")]),
                                (["작업 순서 제어", "집게"], [("풀기", ">")])],
     None),
    ("7. 복귀", ["로봇"], [(["작업 순서 제어", "판정·로그"], [("한 판 결과 (6장 끝난 뒤)", ">")])],
     "__end__"),
]

COL = [0, 11, 21, 75, 100]   # 단계 | 누가 | 주고받는 것 | 넘어가는 조건
HEAD_H, LINE_H, PAD = 6, 9, 3
heights = [len(r[2]) * LINE_H + PAD * 2 for r in rows]
total = HEAD_H + sum(heights)

fig, ax = plt.subplots(figsize=(18, total * 0.16))
ax.set_xlim(0, 100); ax.set_ylim(0, total); ax.axis("off")

# 머리글
y_top = total
ax.add_patch(plt.Rectangle((0, y_top - HEAD_H), 100, HEAD_H, fc="#4B3F8F", ec="none"))
for i, h in enumerate(["단계", "누가 일하나", "주고받는 것", "다음 단계로 넘어가는 조건"]):
    ax.text((COL[i] + COL[i + 1]) / 2, y_top - HEAD_H / 2, h, ha="center", va="center",
            fontsize=12, color="white", fontweight="bold")
y = y_top - HEAD_H

BW, BH = 9.0, 5.2
for k, (step, who, lines, cond) in enumerate(rows):
    h = heights[k]
    if k % 2 == 0:
        ax.add_patch(plt.Rectangle((0, y - h), 100, h, fc="#F7F7FB", ec="none"))
    ax.plot([0, 100], [y - h, y - h], color="#DDDDDD", lw=0.8)
    cy = y - h / 2
    ax.text((COL[0] + COL[1]) / 2, cy, step, ha="center", va="center", fontsize=11, fontweight="bold")

    # 누가
    if len(who) == 1:
        box(ax, 12.5, cy, 7, 4.2, who[0], WHO[who[0]], fs=10)
    else:
        box(ax, 11.6, cy, 3.8, 4.2, who[0], WHO[who[0]], fs=9)
        arrow(ax, 15.5, 16.6, cy, "")
        box(ax, 16.7, cy, 3.8, 4.2, who[1], WHO[who[1]], fs=9)

    # 주고받는 것
    for j, (names, segs) in enumerate(lines):
        ly = cy + (len(lines) - 1) * LINE_H / 2 - LINE_H * j
        n = len(names)
        gap = (COL[3] - COL[2] - 2 - n * BW) / max(n - 1, 1)
        gap = min(gap, 18)
        x = COL[2] + 1
        xs = []
        for nm in names:
            box(ax, x, ly, BW, BH, nm, name_style(nm))
            xs.append(x); x += BW + gap
        for s, (lab, d) in enumerate(segs):
            a, b = xs[s] + BW + 0.3, xs[s + 1] - 0.3
            if d == ">":
                arrow(ax, a + 0.8, b, ly, lab)
            else:
                arrow(ax, b, a + 0.8, ly, lab)

    # 조건
    if cond == "__end__":
        box(ax, 76.5, cy, 22, 6.2, "남은 판이 있으면 1. 접근으로\n없으면 종료", NOTE, fs=9.5)
    elif cond is None:
        box(ax, 76.5, cy, 22, 4.6, "해제 완료", NOTE, fs=9.5)
    else:
        box(ax, 76.5, cy, 6.5, BH, "감시", MOD)
        arrow(ax, 83.3, 85.3, cy, "")
        box(ax, 85.5, cy, 13.8, 2.0 + 2.2 * (cond.count("\n") + 1), cond, NOTE, fs=9)
    y -= h

ax.text(0.5, -2.5, "모든 단계에서: 감시가 작업자 거리(경고 0.5~1.0m 감속, 보호 0.5m 이내 정지, 붙잡고 정지한 2·3단계 예외)와 충돌을 확인하고, 표시판이 단계·상태·사람이 할 일을 띄운다.",
        fontsize=10, va="top", color="#444444")
ax.set_ylim(-5, total)
fig.savefig("/tmp/fig/work_flow_table.png", dpi=130, bbox_inches="tight", facecolor="white")
print("ok")
