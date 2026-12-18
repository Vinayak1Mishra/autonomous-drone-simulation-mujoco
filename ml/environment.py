"""
Fast 2D training world for the neural pilot.

It copies the rules the drone lives by in MuJoCo: a 160 x 160 map, a 90 degree / 2.5 m scanner,
fog of war, 1.4 m/s cruise speed and a nose that takes time to turn. Compiled with numba so that
hundreds of thousands of flight steps take seconds.
"""
import math
import numpy as np
from numba import njit

N = 160                     # cells per side
HALF = 8.0                  # arena is -8 m .. +8 m
RAYS = 48                   # virtual range readings around the drone
REACH = 2.5                 # metres
STEP = 0.14                 # metres flown per decision (1.4 m/s at 10 decisions a second)
MAX_STEPS = 400
SECTORS = 16                # directions in which the drone remembers having been
INPUTS = RAYS + 3 + SECTORS # ranges, goal distance, last heading (cos, sin), memory
PATIENCE = 90               # decisions without getting closer before a flight is given up
CLEARANCE = np.array([0.0, 14.0, 9.0, 5.0, 2.0, 0.7])


@njit(cache=True)
def cell(v):
    return max(0, min(N - 1, int(math.floor((v + HALF) / (2 * HALF) * (N - 1) + 0.5))))


@njit(cache=True)
def world(g):
    return -HALF + 2 * HALF * g / (N - 1)


@njit(cache=True)
def cost_to_go(grid, gx, gy):
    """Dijkstra from the goal over the whole map: the 'teacher' that always knows the best way."""
    clear = np.zeros((N, N))
    for y in range(N):
        for x in range(N):
            if grid[y, x] != 1: continue
            for dy in range(-5, 6):
                for dx in range(-5, 6):
                    ring = int(math.sqrt(dx * dx + dy * dy) + 1e-9)
                    a, b = y + dy, x + dx
                    if 1 <= ring <= 5 and 0 <= a < N and 0 <= b < N and clear[a, b] < CLEARANCE[ring]:
                        clear[a, b] = CLEARANCE[ring]
    dist = np.full(N * N, np.inf)
    heap_k = np.empty(N * N * 8); heap_v = np.empty(N * N * 8, np.int64); size = 1
    start = gy * N + gx
    dist[start] = 0.0; heap_k[0] = 0.0; heap_v[0] = start
    while size:
        k, v = heap_k[0], heap_v[0]
        size -= 1
        lk, lv = heap_k[size], heap_v[size]
        i = 0
        while True:
            c = 2 * i + 1
            if c >= size: break
            if c + 1 < size and heap_k[c + 1] < heap_k[c]: c += 1
            if heap_k[c] >= lk: break
            heap_k[i] = heap_k[c]; heap_v[i] = heap_v[c]; i = c
        heap_k[i] = lk; heap_v[i] = lv
        if k > dist[v]: continue
        x, y = v % N, v // N
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                if dx == 0 and dy == 0: continue
                a, b = y + dy, x + dx
                if not (0 <= a < N and 0 <= b < N) or grid[a, b] == 1: continue
                nk = k + (1.414 if dx and dy else 1.0) + clear[y, x]
                n = a * N + b
                if nk < dist[n] and size < heap_k.size:
                    dist[n] = nk
                    j = size; size += 1
                    while j > 0:
                        p = (j - 1) >> 1
                        if heap_k[p] <= nk: break
                        heap_k[j] = heap_k[p]; heap_v[j] = heap_v[p]; j = p
                    heap_k[j] = nk; heap_v[j] = n
    return dist.reshape(N, N)


@njit(cache=True)
def teacher_heading(field, x, y):
    """Direction to the point about 0.5 m further along the best route."""
    cx, cy = cell(x), cell(y)
    for _ in range(5):
        bx, by, best = cx, cy, field[cy, cx]
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                a, b = cy + dy, cx + dx
                if 0 <= a < N and 0 <= b < N and field[a, b] < best:
                    best = field[a, b]; bx = b; by = a
        if bx == cx and by == cy: break
        cx, cy = bx, by
    return math.atan2(world(cy) - y, world(cx) - x)


@njit(cache=True)
def scan(truth, seen, x, y, yaw):
    for gy in range(cell(y - REACH), cell(y + REACH) + 1):
        for gx in range(cell(x - REACH), cell(x + REACH) + 1):
            dx, dy = world(gx) - x, world(gy) - y
            if dx * dx + dy * dy > REACH * REACH: continue
            d = math.atan2(dy, dx) - yaw
            if abs(math.atan2(math.sin(d), math.cos(d))) <= math.pi / 4: seen[gy, gx] = truth[gy, gx]


@njit(cache=True)
def blocked(seen, x, y):
    return abs(x) > 7.6 or abs(y) > 7.6 or seen[cell(y), cell(x)] == 1


@njit(cache=True)
def observe(seen, x, y, gx, gy, heading, trail, t, out):
    """What the network sees: everything is measured relative to the direction of the goal."""
    goal = math.atan2(gy - y, gx - x)
    for i in range(RAYS):
        a = goal + 2 * math.pi * i / RAYS
        c, s = math.cos(a), math.sin(a)
        r = 0.0
        while r < REACH and not blocked(seen, x + c * (r + 0.05), y + s * (r + 0.05)): r += 0.05
        out[i] = min(r, REACH) / REACH
    out[RAYS] = min(5.0, math.hypot(gx - x, gy - y)) / 5.0
    out[RAYS + 1] = math.cos(heading - goal)
    out[RAYS + 2] = math.sin(heading - goal)
    # Memory: how much the drone has already been in each direction, ignoring the last 1.5 seconds
    for i in range(SECTORS): out[RAYS + 3 + i] = 0.0
    for k in range(t - 14):
        dx, dy = trail[k, 0] - x, trail[k, 1] - y
        if dx * dx + dy * dy > 2.25: continue
        i = int(math.floor((math.atan2(dy, dx) - goal) / (2 * math.pi) * SECTORS + 0.5)) % SECTORS
        out[RAYS + 3 + i] = min(1.0, out[RAYS + 3 + i] + 0.1)
    return goal


@njit(cache=True)
def room(seen, x, y, a, goal_distance):
    """True if the drone can move in direction a without entering something it has already seen."""
    c, s = math.cos(a), math.sin(a)
    for k in range(1, 10):
        r = 0.05 * k
        if r > goal_distance: break
        for side in (-0.15, 0.0, 0.15):
            if blocked(seen, x + c * r - s * side, y + s * r + c * side): return False
    return True


@njit(cache=True)
def shield(seen, x, y, a, goal_distance):
    """Safety layer: turns the network's choice to the nearest direction that has room."""
    for k in range(13):
        for sign in (1.0, -1.0):
            b = a + sign * k * math.pi / 12
            if room(seen, x, y, b, goal_distance): return b
    return a


@njit(cache=True)
def forward(W1, b1, W2, b2, W3, b3, v):
    h = np.tanh(W1 @ v + b1)
    h = np.tanh(W2 @ h + b2)
    return W3 @ h + b3


@njit(cache=True)
def drop_obstacle(truth, x, y, a, gx, gy, sx, sy):
    """Puts an obstacle 1.3 m or more ahead, unless it would sit on a pad or leave no way round."""
    for k in range(6):
        ox, oy = x + (1.3 + .3 * k) * math.cos(a), y + (1.3 + .3 * k) * math.sin(a)
        radius = np.random.uniform(0.45, 0.6)
        if math.hypot(ox - gx, oy - gy) < radius + 0.55 or math.hypot(ox - sx, oy - sy) < radius + 0.55: continue
        new = truth.copy()
        for gy_ in range(cell(oy - radius), cell(oy + radius) + 1):
            for gx_ in range(cell(ox - radius), cell(ox + radius) + 1):
                if (world(gx_) - ox) ** 2 + (world(gy_) - oy) ** 2 <= radius * radius: new[gy_, gx_] = 1
        field = cost_to_go(new, cell(gx), cell(gy))
        if np.isfinite(field[cell(y), cell(x)]): return True, new, field
    return False, truth, truth.astype(np.float64)


@njit(cache=True)
def fly(truth, field, sx, sy, gx, gy, yaw, drop_at, mode, beta, noise, seed, W1, b1, W2, b2, W3, b3, X, Y):
    """
    One flight. mode 0: network, 1: teacher, 2: fly straight at the goal (baseline).
    At step drop_at an obstacle appears in front of the drone (never, if negative).
    In network mode the teacher takes each decision with probability beta (DAgger).
    Returns (arrived, steps, metres flown, steps spent over an obstacle); fills X, Y.
    """
    np.random.seed(seed)
    seen = np.full((N, N), np.int8(-1))
    for a in range(N):
        for b in range(N):
            if (world(b) - gx) ** 2 + (world(a) - gy) ** 2 < 0.64 or (world(b) - sx) ** 2 + (world(a) - sy) ** 2 < 0.64:
                seen[a, b] = truth[a, b]
    x, y, heading, flown, over = sx, sy, yaw, 0.0, 0
    trail = np.empty((MAX_STEPS, 2))
    closest, progress = np.inf, 0
    for t in range(MAX_STEPS):
        if t == drop_at:
            done, new_truth, new_field = drop_obstacle(truth, x, y, heading, gx, gy, sx, sy)
            if done: truth, field = new_truth, new_field
        for _ in range(2): scan(truth, seen, x, y, yaw)
        distance = math.hypot(gx - x, gy - y)
        if distance < 0.3: return 1, t, flown, over
        if distance < closest - 0.1: closest = distance; progress = t
        if t - progress > PATIENCE: return 0, t, flown, over
        trail[t, 0] = x; trail[t, 1] = y
        goal = observe(seen, x, y, gx, gy, heading, trail, t, X[t])
        best = teacher_heading(field, x, y)
        Y[t, 0] = math.cos(best - goal); Y[t, 1] = math.sin(best - goal)
        if mode == 1 or (mode == 0 and np.random.random() < beta): a = best
        elif mode == 2: a = goal
        else:
            o = forward(W1, b1, W2, b2, W3, b3, X[t])
            a = goal + math.atan2(o[1], o[0])
        a = shield(seen, x, y, a + noise * np.random.normal(), distance)
        heading = a
        x += STEP * math.cos(a); y += STEP * math.sin(a); flown += STEP
        d = math.atan2(math.sin(a - yaw), math.cos(a - yaw))
        yaw += 0.1 * d
        over += truth[cell(y), cell(x)] == 1
    return 0, MAX_STEPS, flown, over


def random_arena(rng):
    """A new landscape with hills, rocks and six pads. The real arena is never used for training."""
    axis = np.linspace(-HALF, HALF, N)
    X, Y = np.meshgrid(axis, axis)
    p = rng.uniform(0, 2 * np.pi, 8)
    s = rng.uniform(0.8, 1.2, 4)
    h = (120 + 60 * np.sin(.4 * s[0] * X + p[0]) * np.cos(.4 * s[0] * Y + p[1])
         + 30 * np.sin(1.1 * s[1] * X + p[2]) * np.cos(.9 * s[1] * Y + p[3])
         + 15 * np.sin(2.5 * s[2] * X + p[4]) * np.sin(2.8 * s[2] * Y + p[5])
         + 5 * np.sin(6 * s[3] * X + p[6]) * np.cos(5.5 * s[3] * Y + p[7]))
    limit = np.quantile(h, rng.uniform(0.45, 0.9))
    grid = (h > limit).astype(np.int8)
    for _ in range(rng.integers(25, 60)):
        x, y = rng.uniform(-7.2, 7.2, 2)
        r = rng.uniform(.5, .75) if rng.random() < .22 else rng.uniform(.24, .4)
        grid[(X - x) ** 2 + (Y - y) ** 2 < r * r] = 1
    pads = []
    while len(pads) < 6:
        c = rng.uniform(-6, 6, 2)
        if all(np.hypot(*(c - q)) > 2.5 for q in pads): pads.append(c)
    for x, y in pads: grid[(X - x) ** 2 + (Y - y) ** 2 < 0.65 ** 2] = 0
    return grid, np.array(pads)
