"""
重さと床を考えた手の検査: 接地の範囲と、重心が支えの中にあるか.

- 床は z = 0。モジュールは z < 0 に入れない
- 接地の範囲: z = 0 のモジュールは、決めた 1 つの範囲 (既定 3×3 マス) にずっと収まる
- 安定: 全体の重心 (各モジュールの中心に同じ重さ) を床に落とした点が、
  床に接しているモジュールの底面をすべて囲む凸多角形の中 (縁を含む) にある。
  手の途中も確かめる。動くモジュールは中心が一直線に動くとし、
  床の上を滑るモジュールは途中も支え、上下に動くモジュールは途中では支えない

座標はマス単位。ROS に依存しないので単体テストできる。
"""

from mocube_planner.model import moving_ids

EPS = 1e-9
SAMPLES = 20  # 手の途中を何等分して確かめるか


class Area:
    """接地してよい範囲 (x と y の両端を含む格子座標)."""

    def __init__(self, x0, y0, size_x=3, size_y=3):
        self.x0, self.y0 = x0, y0
        self.x1, self.y1 = x0 + size_x - 1, y0 + size_y - 1

    def contains(self, cell):
        return self.x0 <= cell[0] <= self.x1 and self.y0 <= cell[1] <= self.y1

    def __repr__(self):
        return f'x {self.x0}..{self.x1}, y {self.y0}..{self.y1}'


def find_area(shapes, size=3):
    """
    形 (座標の集合) の並び shapes の接地をすべて含む size×size の範囲を返す. なければ ValueError.

    いくつもあるときは、接地の中心にいちばん近いもの。
    """
    ground = {c for cells in shapes for c in cells if c[2] == 0}
    if not ground:
        raise ValueError('床に接しているモジュールがありません')
    xs = [c[0] for c in ground]
    ys = [c[1] for c in ground]
    candidates = [
        Area(x0, y0, size, size)
        for x0 in range(max(xs) - size + 1, min(xs) + 1)
        for y0 in range(max(ys) - size + 1, min(ys) + 1)
    ]
    if not candidates:
        raise ValueError(
            f'接地 (x {min(xs)}..{max(xs)}, y {min(ys)}..{max(ys)}) が {size}×{size} に収まりません')
    cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)

    def distance(area):
        return ((area.x0 + area.x1) / 2 - cx) ** 2 + ((area.y0 + area.y1) / 2 - cy) ** 2

    return min(candidates, key=distance)


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def convex_hull(points):
    """2 次元の点の凸包 (反時計回り)."""
    points = sorted(set(points))
    if len(points) <= 2:
        return points
    lower, upper = [], []
    for p in points:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= EPS:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= EPS:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def inside(hull, point):
    """点 point が凸包の中 (縁を含む) にあるか. 底面は正方形なので凸包は必ず面積を持つ."""
    n = len(hull)
    return all(_cross(hull[k], hull[(k + 1) % n], point) >= -EPS for k in range(n))


def support_and_center(centers, supports):
    """
    重心を床に落とした点と、支えの凸包を返す.

    centers: 全モジュールの中心 [(x, y, z), ...]
    supports: 床に接しているモジュールの中心の (x, y) の並び
    """
    n = len(centers)
    center = (sum(c[0] for c in centers) / n, sum(c[1] for c in centers) / n)
    corners = [
        (x + dx, y + dy) for x, y in supports for dx in (-0.5, 0.5) for dy in (-0.5, 0.5)]
    return center, convex_hull(corners)


def check_state(positions, area):
    """形 {ID: 座標} が床と接地の範囲と安定の条件を満たさなければ ValueError."""
    below = sorted(i for i, c in positions.items() if c[2] < 0)
    if below:
        raise ValueError(f'床より下にいます: ID {below}')
    outside = sorted(i for i, c in positions.items() if c[2] == 0 and not area.contains(c))
    if outside:
        raise ValueError(f'接地の範囲 ({area}) の外で床に接しています: ID {outside}')
    supports = [c[:2] for c in positions.values() if c[2] == 0]
    if not supports:
        raise ValueError('床に接しているモジュールがありません')
    center, hull = support_and_center(list(positions.values()), supports)
    if not inside(hull, center):
        raise ValueError(f'重心 ({center[0]:.2f}, {center[1]:.2f}) が支えの外にあります')


def check_motion(positions, module, step, area):
    """
    手の前後と途中で、床と接地の範囲と安定の条件を満たさなければ ValueError.

    module は 1 台の ID か、まとめて動かす ID の並び (塊)。手そのものの検査は model.check_move。
    """
    group = set(moving_ids(module))
    after = {i: tuple(c + s for c, s in zip(p, step)) if i in group else p
             for i, p in positions.items()}
    check_state(positions, area)
    check_state(after, area)
    vertical = step[2] != 0
    for k in range(1, SAMPLES):
        s = k / SAMPLES
        centers, supports = [], []
        for i, p in positions.items():
            if i in group:
                c = tuple(a + s * b for a, b in zip(p, step))
                if not vertical and c[2] == 0:
                    supports.append(c[:2])
            else:
                c = p
                if c[2] == 0:
                    supports.append(c[:2])
            centers.append(c)
        if not supports:
            raise ValueError(f'手の途中 ({s:.2f}) で床に接しているモジュールがありません')
        center, hull = support_and_center(centers, supports)
        if not inside(hull, center):
            raise ValueError(
                f'手の途中 ({s:.2f}) で重心 ({center[0]:.2f}, {center[1]:.2f}) が支えの外に出ます')
