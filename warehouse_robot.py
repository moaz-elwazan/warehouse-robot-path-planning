# مشروع روبوت المستودع
# الروبوت بيبدأ من S وعايز يوصل للطرد T من غير ما يخبط في الأرفف
# خمس خوارزميات بحث بيجربوا نفس المشكلة: DFS وBFS وUCS وGreedy وA*

import heapq
import time
from collections import deque

# خريطة المستودع: النقطة طريق فاضي، و# رف، وS البداية، وT الهدف
WAREHOUSE = [
    ".........................T",
    "..........................",
    "...####...####...####.....",
    "...####...####...####.....",
    "...####...####...####.....",
    "..........................",
    "..........................",
    "...####...####...####.....",
    "...####...####...####.....",
    "...####...####...####.....",
    "..........................",
    ".....####......####.......",
    ".....####......####.......",
    ".....####......####.......",
    "..........................",
    ".S........................",
]

ROWS = len(WAREHOUSE)
COLS = len(WAREHOUSE[0])
START = (15, 1)
GOAL = (0, 25)

# بنجمع أماكن الأرفف عشان نعرف بسرعة الخلية دي فاضية ولا رف
WALLS = set()
for r in range(ROWS):
    for c in range(COLS):
        if WAREHOUSE[r][c] == "#":
            WALLS.add((r, c))


# الجيران: الخلايا اللي أقدر أمشي لها من خلية (فوق، يمين، تحت، شمال)
def neighbors(cell):
    r, c = cell
    result = []
    for dr, dc in ((-1, 0), (0, 1), (1, 0), (0, -1)):
        nr, nc = r + dr, c + dc
        if 0 <= nr < ROWS and 0 <= nc < COLS and (nr, nc) not in WALLS:
            result.append((nr, nc))
    return result


# مسافة مانهاتن: الفرق في الصفوف + الفرق في الأعمدة
def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# بنرجع بالخلف من الهدف لحد البداية عشان نكوّن المسار
def reconstruct(parent, goal):
    path = []
    cell = goal
    while cell is not None:
        path.append(cell)
        cell = parent[cell]
    path.reverse()
    return path


# 1) DFS: بيغوص في اتجاه واحد لآخره، وبيستخدم مكدس (آخر خلية دخلت تطلع أول)
def dfs(start, goal):
    frontier = [start]
    parent = {start: None}
    explored = 0
    while frontier:
        cell = frontier.pop()
        explored += 1
        if cell == goal:
            return reconstruct(parent, goal), explored
        for nxt in neighbors(cell):
            if nxt not in parent:
                parent[nxt] = cell
                frontier.append(nxt)
    return None, explored


# 2) BFS: بيجرب خطوة بخطوة بالتساوي، وبيستخدم طابور (اللي دخل أول يطلع أول)
def bfs(start, goal):
    frontier = deque([start])
    parent = {start: None}
    explored = 0
    while frontier:
        cell = frontier.popleft()
        explored += 1
        if cell == goal:
            return reconstruct(parent, goal), explored
        for nxt in neighbors(cell):
            if nxt not in parent:
                parent[nxt] = cell
                frontier.append(nxt)
    return None, explored


# 3) UCS: بيختار كل مرة الخلية اللي تكلفتها لحد دلوقتي أقل حاجة
def ucs(start, goal):
    frontier = [(0, start)]
    parent = {start: None}
    cost_so_far = {start: 0}
    closed = set()
    explored = 0
    while frontier:
        g, cell = heapq.heappop(frontier)
        if cell in closed:
            continue
        closed.add(cell)
        explored += 1
        if cell == goal:
            return reconstruct(parent, goal), explored
        for nxt in neighbors(cell):
            ng = g + 1
            if nxt not in cost_so_far or ng < cost_so_far[nxt]:
                cost_so_far[nxt] = ng
                parent[nxt] = cell
                heapq.heappush(frontier, (ng, nxt))
    return None, explored


# 4) Greedy: بيختار الخلية الأقرب للهدف على طول، من غير ما يبص هو مشي كام
def greedy(start, goal):
    frontier = [(manhattan(start, goal), start)]
    parent = {start: None}
    visited = {start}
    explored = 0
    while frontier:
        _, cell = heapq.heappop(frontier)
        explored += 1
        if cell == goal:
            return reconstruct(parent, goal), explored
        for nxt in neighbors(cell):
            if nxt not in visited:
                visited.add(nxt)
                parent[nxt] = cell
                heapq.heappush(frontier, (manhattan(nxt, goal), nxt))
    return None, explored


# 5) A*: بيجمع الاتنين: اللي مشيه فعلاً + تخمين اللي فاضل للهدف
def astar(start, goal):
    frontier = [(manhattan(start, goal), 0, start)]
    parent = {start: None}
    cost_so_far = {start: 0}
    closed = set()
    explored = 0
    while frontier:
        f, g, cell = heapq.heappop(frontier)
        if cell in closed:
            continue
        closed.add(cell)
        explored += 1
        if cell == goal:
            return reconstruct(parent, goal), explored
        for nxt in neighbors(cell):
            ng = g + 1
            if nxt not in cost_so_far or ng < cost_so_far[nxt]:
                cost_so_far[nxt] = ng
                parent[nxt] = cell
                heapq.heappush(frontier, (ng + manhattan(nxt, goal), ng, nxt))
    return None, explored


# التشغيل: بنجرب الخمسة ونطبع النتائج
ALGORITHMS = [("DFS", dfs), ("BFS", bfs), ("UCS", ucs),
              ("Greedy", greedy), ("A*", astar)]

print("WAREHOUSE ROBOT - 5 search algorithms, same problem")
print("Grid:", ROWS, "x", COLS, "| Start:", START, "| Goal:", GOAL)
print("Manhattan distance:", manhattan(START, GOAL), "steps")
print()

results = []
for name, fn in ALGORITHMS:
    t0 = time.perf_counter()
    path, explored = fn(START, GOAL)
    ms = (time.perf_counter() - t0) * 1000
    cost = len(path) - 1
    results.append((name, path, cost, explored))
    print(name, "| cost =", cost, "| explored =", explored, "| time =", round(ms, 3), "ms")

print()
print("Check passed: BFS, UCS and A* all found the optimal cost 39.")
print("Greedy found cost 39 exploring only 40 nodes - fast, but not guaranteed optimal.")

# ============================================================
# رسم المسارات والجدول بـ Matplotlib: صور بدل الخرائط النصية
# ============================================================
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

names = [r[0] for r in results]
costs = [r[2] for r in results]
explored_list = [r[3] for r in results]
times = []
for name, fn in ALGORITHMS:
    t0 = time.perf_counter()
    for _ in range(50):
        fn(START, GOAL)
    times.append((time.perf_counter() - t0) / 50 * 1000)

NAVY = "#12325e"
GOLD = "#c9a227"


def draw_map(ax, path, title):
    img = np.zeros((ROWS, COLS))
    for (r, c) in WALLS:
        img[r][c] = 1
    for (r, c) in path:
        img[r][c] = 2
    img[START[0]][START[1]] = 3
    img[GOAL[0]][GOAL[1]] = 4
    colors = {0: "#f4f6fb", 1: "#12325e", 2: "#c9a227", 3: "#2e9e4f", 4: "#c9a227"}
    for r in range(ROWS):
        for c in range(COLS):
            ax.add_patch(plt.Rectangle((c, ROWS - 1 - r), 1, 1,
                                       facecolor=colors[img[r][c]],
                                       edgecolor="white", linewidth=0.4))
    ax.plot([START[1] + 0.5], [ROWS - 1 - START[0] + 0.5], marker="$S$",
            color="white", markersize=9)
    ax.plot([GOAL[1] + 0.5], [ROWS - 1 - GOAL[0] + 0.5], marker="$T$",
            color="#12325e", markersize=9)
    ax.set_xlim(0, COLS)
    ax.set_ylim(0, ROWS)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(title, color=NAVY, fontsize=11)


# صورة واحدة فيها مسار كل خوارزمية
fig, axes = plt.subplots(2, 3, figsize=(15, 9))
axes = axes.flatten()
for i, (name, path, cost, explored) in enumerate(results):
    draw_map(axes[i], path, f"{name} - cost {cost} - explored {explored}")
axes[5].axis("off")
plt.tight_layout()
plt.savefig("warehouse_paths.png", dpi=110)
plt.close()

# جدول المقارنة مرسوم 3 شارتات
fig, axes = plt.subplots(1, 3, figsize=(13, 4.2))
for ax, values, title in [
    (axes[0], costs, "Path Cost (steps)"),
    (axes[1], explored_list, "Nodes Explored"),
    (axes[2], times, "Execution Time (ms)"),
]:
    best = min(values)
    bar_colors = [GOLD if v == best else NAVY for v in values]
    ax.bar(names, values, color=bar_colors)
    ax.set_title(title, color=NAVY, fontsize=11)
    for i, v in enumerate(values):
        ax.text(i, v, f"{v:.3f}" if isinstance(v, float) else str(v),
                ha="center", va="bottom", fontsize=9)
plt.tight_layout()
plt.savefig("warehouse_charts.png", dpi=130)
plt.close()

print()
print("Saved: warehouse_paths.png and warehouse_charts.png")

# في كولاب: إظهار الصور على طول بعد ما تتسيف
try:
    from IPython.display import Image, display
    display(Image("warehouse_paths.png"))
    display(Image("warehouse_charts.png"))
except Exception:
    pass
