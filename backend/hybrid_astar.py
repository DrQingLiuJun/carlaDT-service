"""Hybrid A* 衔接规划器。

用途：当原生车道导航无法直接使用（起点在车道外、朝向不一致、目标不可达、
转弯半径不足）时，用混合 A* 从车辆当前位姿规划一段连续可行驶的轨迹，
衔接到最近的可行车道（或直接到目标），再由车道规划接续，形成一条连续轨迹。
"""
import heapq
import math
import time
try:from backend.planning_cancel import check_cancelled
except ModuleNotFoundError:from planning_cancel import check_cancelled

STEP = 0.6            # 每次前进/后退的弧长（米）
XY_RES = 0.6          # 位置栅格
YAW_RES = math.radians(12.0)
MAX_EXPAND = 30000
TIME_BUDGET = 3.0     # 单次规划的时间上限（秒）


def _dubins_words(start, goal, radius):
    """Return exact forward circular/straight connectors in normalized length."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    distance = math.hypot(dx, dy) / radius
    bearing = math.atan2(dy, dx)
    alpha = (start[2] - bearing) % (2 * math.pi)
    beta = (goal[2] - bearing) % (2 * math.pi)
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    cab = math.cos(alpha - beta)
    mod = lambda value: value % (2 * math.pi)
    words = []

    squared = 2 + distance**2 - 2 * cab + 2 * distance * (sa - sb)
    if squared >= 0:
        tangent = math.atan2(cb - ca, distance + sa - sb)
        words.append(('LSL', (mod(-alpha + tangent), math.sqrt(squared), mod(beta - tangent))))
    squared = 2 + distance**2 - 2 * cab + 2 * distance * (-sa + sb)
    if squared >= 0:
        tangent = math.atan2(ca - cb, distance - sa + sb)
        words.append(('RSR', (mod(alpha - tangent), math.sqrt(squared), mod(-beta + tangent))))
    squared = distance**2 - 2 + 2 * cab + 2 * distance * (sa + sb)
    if squared >= 0:
        straight = math.sqrt(squared)
        tangent = math.atan2(-ca - cb, distance + sa + sb) - math.atan2(-2.0, straight)
        words.append(('LSR', (mod(-alpha + tangent), straight, mod(-beta + tangent))))
    squared = distance**2 - 2 + 2 * cab - 2 * distance * (sa + sb)
    if squared >= 0:
        straight = math.sqrt(squared)
        tangent = math.atan2(ca + cb, distance - sa - sb) - math.atan2(2.0, straight)
        words.append(('RSL', (mod(alpha - tangent), straight, mod(beta - tangent))))

    value = (6 - distance**2 + 2 * cab + 2 * distance * (sa - sb)) / 8
    if abs(value) <= 1:
        middle = mod(2 * math.pi - math.acos(value))
        first = mod(alpha - math.atan2(ca - cb, distance - sa + sb) + middle / 2)
        words.append(('RLR', (first, middle, mod(alpha - beta - first + middle))))
    value = (6 - distance**2 + 2 * cab + 2 * distance * (-sa + sb)) / 8
    if abs(value) <= 1:
        middle = mod(2 * math.pi - math.acos(value))
        first = mod(-alpha - math.atan2(ca - cb, distance + sa - sb) + middle / 2)
        words.append(('LRL', (first, middle, mod(beta - alpha - first + middle))))
    return sorted(words, key=lambda word: sum(word[1]))


def forward_connections(start, goal, wheelbase, max_steer_deg, is_free=None, spacing=0.10, max_length=math.inf):
    """Enumerate forward-only paths with exact endpoint poses and bounded curvature."""
    radius_min = wheelbase / math.tan(math.radians(max_steer_deg))
    initial = (start[0], start[1], math.radians(start[2]))
    target = (goal[0], goal[1], math.radians(goal[2]))
    for factor in (1.0, 1.15, 1.4, 1.8, 2.3):
        radius = radius_min * factor
        for modes, lengths in _dubins_words(initial, target, radius):
            if sum(lengths)*radius > max_length+.01:
                continue
            x, y, yaw = initial
            # Reject long invalid arcs cheaply. Survivors still pass every original sample.
            if is_free is not None and sum(lengths)*radius > 3.:
                rejected = False
                for mode, arc in zip(modes, lengths):
                    count = max(1, math.ceil(arc*radius/spacing))
                    curvature = (1 if mode == 'L' else -1 if mode == 'R' else 0)/radius
                    for i in range(12, count+12, 12):
                        dist = min(i, count)*arc*radius/count
                        angle = yaw + dist*curvature
                        px = x + ((math.sin(angle)-math.sin(yaw))/curvature if curvature else dist*math.cos(yaw))
                        py = y + ((math.cos(yaw)-math.cos(angle))/curvature if curvature else dist*math.sin(yaw))
                        if not is_free(px, py, math.degrees(_wrap(angle))):
                            rejected = True
                            break
                    if rejected:
                        break
                    x, y, yaw = px, py, angle
                if rejected:
                    continue
                x, y, yaw = initial
            route = [(x, y, math.degrees(yaw), 0.0)]
            valid = True
            for mode, normalized_length in zip(modes, lengths):
                curvature = (1.0 if mode == 'L' else -1.0 if mode == 'R' else 0.0) / radius
                length = normalized_length * radius
                count = max(1, int(math.ceil(length / spacing)))
                step = length / count
                for _ in range(count):
                    next_yaw = yaw + curvature * step
                    if abs(curvature) < 1e-9:
                        x += step * math.cos(yaw)
                        y += step * math.sin(yaw)
                    else:
                        x += (math.sin(next_yaw) - math.sin(yaw)) / curvature
                        y += (math.cos(yaw) - math.cos(next_yaw)) / curvature
                    yaw = _wrap(next_yaw)
                    if is_free is not None and not is_free(x, y, math.degrees(yaw)):
                        valid = False
                        break
                    route.append((x, y, math.degrees(yaw), curvature))
                if not valid:
                    break
            if valid and math.hypot(x - target[0], y - target[1]) < 1e-5 and abs(_wrap(yaw - target[2])) < 1e-5:
                route[-1] = (target[0], target[1], goal[2], route[-1][3])
                yield route


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def _heuristic(x, y, yaw, gx, gy, gyaw):
    d = math.hypot(gx - x, gy - y)
    dy = abs(_wrap(gyaw - yaw))
    return d + 1.2 * dy


def _grid_costs(start, goal, is_free, resolution=0.8):
    """Obstacle-aware lower-dimensional guidance for the vehicle search."""
    margin = max(10.0, min(20.0, math.hypot(goal[0] - start[0], goal[1] - start[1]) * 0.5))
    lower_x = min(start[0], goal[0]) - margin
    lower_y = min(start[1], goal[1]) - margin
    nx = int(math.ceil((abs(goal[0] - start[0]) + 2 * margin) / resolution))
    ny = int(math.ceil((abs(goal[1] - start[1]) + 2 * margin) / resolution))
    free_cache = {}

    def key(x, y):
        return round((x - lower_x) / resolution), round((y - lower_y) / resolution)

    def free(index):
        ix, iy = index
        if not 0 <= ix <= nx or not 0 <= iy <= ny:
            return False
        if index not in free_cache:
            free_cache[index] = is_free(lower_x + ix * resolution, lower_y + iy * resolution)
        return free_cache[index]

    target = key(*goal[:2])
    queue = [(0.0, target)]
    costs = {target: 0.0}
    while queue:
        check_cancelled()
        cost, current = heapq.heappop(queue)
        if cost != costs[current]:
            continue
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            child = current[0] + dx, current[1] + dy
            new_cost = cost + resolution * math.hypot(dx, dy)
            if new_cost >= costs.get(child, math.inf) or not free(child):
                continue
            costs[child] = new_cost
            heapq.heappush(queue, (new_cost, child))
    return lambda x, y: costs.get(key(x, y), math.hypot(goal[0] - x, goal[1] - y) * 3.0)


def plan(start, goal, wheelbase, max_steer_deg, allow_reverse=True,
         step=STEP, xy_res=XY_RES, yaw_res=YAW_RES, max_expand=MAX_EXPAND,
         time_budget=TIME_BUDGET, is_free=None, collision_step=0.18):
    """start/goal = (x, y, yaw_deg)；返回 [(x, y, yaw_deg, curvature), ...]。

    只用运动学模型推进（符合车辆物理），不产生瞬移。
    is_free(x, y, yaw) 可检查整车占地；旧的 is_free(x, y) 回调仍兼容。
    """
    sx, sy, syaw = start[0], start[1], math.radians(start[2])
    gx, gy, gyaw = goal[0], goal[1], math.radians(goal[2])
    max_steer = math.radians(max_steer_deg)

    steers = [-max_steer, -max_steer * 0.5, 0.0, max_steer * 0.5, max_steer]
    dirs = [1.0, -1.0] if allow_reverse else [1.0]

    def key(x, y, yaw):
        return (int(round(x / xy_res)), int(round(y / xy_res)),
                int(round(_wrap(yaw) / yaw_res)))

    def free(x, y, yaw):
        if is_free is None:
            return True
        try:
            return is_free(x, y, math.degrees(yaw))
        except TypeError:
            return is_free(x, y)

    def free_degrees(x, y, yaw):
        return free(x, y, math.radians(yaw))

    def point_free(x, y):
        if is_free is None:
            return True
        try:
            return is_free(x, y)
        except TypeError:
            return free(x, y, 0.0)

    obstacle_cost = _grid_costs(start, goal, point_free) if is_free is not None else lambda x, y: math.hypot(gx - x, gy - y)

    def heuristic(x, y, yaw):
        return max(math.hypot(gx - x, gy - y), obstacle_cost(x, y)) + 0.5 * abs(_wrap(gyaw - yaw))

    if not free(sx, sy, syaw):
        return None

    start_node = (sx, sy, syaw)
    frontier = [(heuristic(sx, sy, syaw), 0.0, key(sx, sy, syaw), start_node, None)]
    best = {key(sx, sy, syaw): 0.0}
    parent = {}
    nodes = {}
    counter = 0
    expanded = 0
    deadline = time.monotonic() + time_budget

    while frontier and expanded < max_expand:
        check_cancelled()
        if expanded % 16 == 0 and time.monotonic() > deadline:
            break
        _, g, k, node, par = heapq.heappop(frontier)
        if k in nodes:      # 已扩展
            continue
        nodes[k] = node
        parent[k] = par
        expanded += 1
        x, y, yaw = node
        if not allow_reverse and expanded % 48 == 1 and math.hypot(gx - x, gy - y) < 10.0:
            connection = next(forward_connections((x, y, math.degrees(yaw)), goal, wheelbase, max_steer_deg, is_free=free_degrees), None)
            if connection:
                prefix = _reconstruct(k, nodes, parent, x, y, yaw, wheelbase)
                return prefix + connection[1:]
        if math.hypot(gx - x, gy - y) < min(step * 0.45, xy_res * 0.65) and abs(_wrap(gyaw - yaw)) < yaw_res * 0.75:
            return _reconstruct(k, nodes, parent, gx, gy, gyaw, wheelbase)
        for d in dirs:
            for st in steers:
                curvature = math.tan(st) / wheelbase
                count = max(1, int(math.ceil(step / max(collision_step, 0.04))))
                substep = step / count
                nx, ny, nyaw = x, y, yaw
                collision = False
                for _ in range(count):
                    signed_distance = d * substep
                    next_yaw = _wrap(nyaw + signed_distance * curvature)
                    if abs(curvature) < 1e-9:
                        next_x = nx + signed_distance * math.cos(nyaw)
                        next_y = ny + signed_distance * math.sin(nyaw)
                    else:
                        next_x = nx + (math.sin(next_yaw) - math.sin(nyaw)) / curvature
                        next_y = ny + (math.cos(nyaw) - math.cos(next_yaw)) / curvature
                    nx, ny, nyaw = next_x, next_y, next_yaw
                    if not free(nx, ny, nyaw):
                        collision = True
                        break
                if collision:
                    continue
                nk = key(nx, ny, nyaw)
                if nk in best and best[nk] <= g + step * 0.05:
                    continue
                ng = g + step * (1.0 if d > 0 else 1.6) + step * 0.35 * abs(st) / max(max_steer, 1e-6)
                if ng < best.get(nk, 1e18):
                    best[nk] = ng
                    counter += 1
                    heapq.heappush(frontier, (
                        ng + heuristic(nx, ny, nyaw),
                        ng, nk, (nx, ny, nyaw), k))
    return None


def _reconstruct(k, nodes, parent, gx, gy, gyaw, wheelbase):
    chain = []
    while k is not None:
        chain.append(nodes[k])
        k = parent.get(k)
    chain.reverse()
    out = []
    for i, (x, y, yaw) in enumerate(chain):
        if i + 1 < len(chain):
            nx, ny, nyaw = chain[i + 1]
            ds = math.hypot(nx - x, ny - y)
            kappa = _wrap(nyaw - yaw) / ds if ds > 1e-6 else 0.0
        else:
            kappa = 0.0
        out.append((x, y, math.degrees(yaw), kappa))
    # 末点精确落到目标位姿，保证与后续车道轨迹严格衔接
    if out:
        out[-1] = (gx, gy, math.degrees(gyaw), 0.0)
    return out
