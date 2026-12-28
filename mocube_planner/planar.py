"""
x-z 平面の中だけの手で、今の形から行ける形をすべて調べ、選んだ形への手の列を作る.

手の条件は plan --stable と同じ (stability.py): 接地がずっと size マスの範囲に収まり、途中も倒れない。
5 台なら形が少ないので、行ける形を探し尽くせる。ID1 は動かないので、同じ形でも置き方 (ID1 が
形のどのマスになるか) はいくつかあり、手数の少ない置き方から試す。
"""

from mocube_planner.backends.search import NoSolution, SearchBackend
from mocube_planner.commands import build_plan, MAX_REPLAY_ERROR, replay
from mocube_planner.model import STATIC_ID
from mocube_planner.shape_fit import normalize
from mocube_planner.stability import Area, check_state


class PlanarSearch(SearchBackend):
    """y の向きに動く手を使わない SearchBackend."""

    def _neighbors(self, origin, cells, banned):
        for found in super()._neighbors(origin, cells, banned):
            if found[2][1] == 0:
                yield found


def shape_of(cells):
    """(x, y, z) の座標の集まりの形 (x, z) を返す."""
    return normalize((c[0], c[2]) for c in cells)


def tips_over(shape):
    """形 (x, z) を床に置いて立てたとき、重心が支えの外に出て倒れるか."""
    cells = {i: (x, 0, z) for i, (x, z) in enumerate(sorted(normalize(shape)))}
    try:
        check_state(cells, Area(0, 0, len(cells), 1))
    except ValueError:
        return True
    return False


class PlanarPlanner:

    def __init__(self, initial, size=5, max_group=3):
        """今の形 initial ({ID: 座標}、ID1 が原点) から行ける形を調べる. 条件に合わなければ ValueError."""
        if len({c[1] for c in initial.values()}) != 1:
            raise ValueError('初期形状が x-z 平面に並んでいません')
        floor = min(c[2] for c in initial.values())
        if floor != 0:
            raise ValueError('ID1 が床に接していません (ID1 は z = 0 に置いてください)')
        self.initial = dict(initial)
        ground = [c[0] for c in initial.values() if c[2] == 0]
        y = initial[STATIC_ID][1]
        self._routes = {}  # 形 -> [(手数, 番号, 目標の座標, 探索器), ...]
        reason = f'接地が {size} マスに収まりません'
        for x0 in range(max(ground) - size + 1, min(ground) + 1):
            area = Area(x0, y, size, 1)
            try:
                check_state(initial, area)
            except ValueError as error:
                reason = str(error)
                continue
            search = PlanarSearch(area, max_group=max_group, weight=1.0)
            for cells, moves in self._explore(search).items():
                routes = self._routes.setdefault(shape_of(cells), [])
                routes.append((moves, len(routes), cells, search))
        if not self._routes:
            raise ValueError(f'初期形状が条件を満たしません: {reason}')
        for routes in self._routes.values():
            routes.sort(key=lambda r: r[:2])

    def _explore(self, search):
        start = frozenset(self.initial.values())
        moves = {start: 0}
        queue = [start]
        for cells in queue:
            for after, _, _ in search._neighbors(self.initial[STATIC_ID], cells, ()):
                if after not in moves:
                    moves[after] = moves[cells] + 1
                    queue.append(after)
        return moves

    @property
    def shapes(self):
        """{行ける形: 手数}. 今の形 (0 手) も含む."""
        return {shape: routes[0][0] for shape, routes in self._routes.items()}

    def plan(self, shape, speed_deg=100.0):
        """形への計画 (commands.build_plan の dict) を返す. 作れなければ NoSolution."""
        for _, _, goal, search in self._routes.get(normalize(shape), ()):
            try:
                moves = search.find_moves(self.initial, goal)
            except NoSolution:
                continue
            plan = build_plan(self.initial, moves, goal, speed_deg, search.area)
            if replay(plan) <= MAX_REPLAY_ERROR:
                return plan
        raise NoSolution('この形への手の列がありません')
