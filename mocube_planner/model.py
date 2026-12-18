"""
mocube の変形のモデル: 状態 (ID -> 格子座標) と、1 台または塊を 1 マス動かす手の検査.

塊の手は、ID1 を含まない連結なモジュールの組をまとめて 1 マス平行移動する。
塊と残りの間の接触面 (動く向きと平行なもの) のサーボをすべて回すので、塊も残りもそれぞれ 1 つの剛体として動く。

ROS に依存しないので単体テストできる。
ID は 1 から振る (実機の ID と同じく 1 始まり)。ID1 (STATIC_ID) は原点に固定で、
シナリオファイルでは static のモジュールが ID1、残りが並び順に ID2, ID3, ... になる。
"""

import json
from pathlib import Path

from mocube_estimator.geometry import contacts  # noqa: F401  (ここからも使えるようにする)

# 動かないモジュールの ID。シナリオの static のモジュールで、原点にいる
STATIC_ID = 1

SIDES = tuple(
    tuple((sign if axis == i else 0) for i in range(3))
    for axis in range(3) for sign in (1, -1))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def load_scenario(path):
    """シナリオの JSON を {ID: 座標} で返す. static のモジュールが ID1 で、その座標が原点."""
    modules = json.loads(Path(path).read_text(encoding='utf-8'))['modules']
    modules.sort(key=lambda m: not m.get('static', False))
    if sum(m.get('static', False) for m in modules) != 1:
        raise ValueError('static のモジュール (ID1) はちょうど 1 台にしてください')
    origin = modules[0]['position']
    return {i: tuple(p - o for p, o in zip(m['position'], origin))
            for i, m in enumerate(modules, STATIC_ID)}


def is_connected(cells):
    cells = set(cells)
    stack = [next(iter(cells))]
    seen = {stack[0]}
    while stack:
        cell = stack.pop()
        for side in SIDES:
            neighbor = add(cell, side)
            if neighbor in cells and neighbor not in seen:
                seen.add(neighbor)
                stack.append(neighbor)
    return len(seen) == len(cells)


def clusters(cells):
    """格子点の集まりを、面でつながった塊 (格子点の集合) のリストに分ける."""
    remaining = set(cells)
    found = []
    while remaining:
        stack = [remaining.pop()]
        cluster = set(stack)
        while stack:
            cell = stack.pop()
            for side in SIDES:
                neighbor = add(cell, side)
                if neighbor in remaining:
                    remaining.discard(neighbor)
                    cluster.add(neighbor)
                    stack.append(neighbor)
        found.append(cluster)
    return found


def moving_ids(module):
    """手の module (ID か ID の並び) を ID のタプルにする."""
    return (module,) if isinstance(module, int) else tuple(module)


def check_move(positions, module, step):
    """
    Mocube で実行できない手なら ValueError.

    module は 1 台の ID か、まとめて動かす ID の並び。並びは 1 つにつながっていなくてよく、
    離れた塊がいくつかあれば、それらを同じ向きに同時に動かす手になる (塊ごとに支えが要る)。
    """
    group = moving_ids(module)
    name = f'ID{group[0]}' if len(group) == 1 else f'塊 {list(group)}'
    if STATIC_ID in group:
        raise ValueError(f'ID{STATIC_ID} は動かせません')
    if len(set(group)) != len(group) or not group:
        raise ValueError(f'動かすモジュールの並びが正しくありません: {list(group)}')
    if sorted(map(abs, step)) != [0, 0, 1]:
        raise ValueError(f'1 軸 1 マスの移動ではありません: {step}')
    sources = [positions[i] for i in group]
    rest = {c for i, c in positions.items() if i not in group}
    if any(add(c, step) in rest for c in sources):
        raise ValueError(f'{name}: 移動先がふさがっています')
    sides = [s for s in SIDES if dot(s, step) == 0]
    for cluster in clusters(sources):
        if not any(add(c, s) in rest and add(add(c, step), s) in rest
                   for c in cluster for s in sides):
            where = '' if len(cluster) == len(sources) else f' ({sorted(cluster)} の塊)'
            raise ValueError(f'{name}: 移動の前後で同じ側の支えがありません{where}')
    if not is_connected(rest):
        raise ValueError(f'{name}: 動かすと全体が分かれます')
    if not is_connected(rest | {add(c, step) for c in sources}):
        raise ValueError(f'{name}: 動かしたあと全体が分かれます')


def unreachable_reason(initial, goal):
    """
    1 台ずつの手では届かないことが手を探さずにわかる場合、その理由を返す.

    移動先の支えは移動軸の座標が移動先と同じなので、1 手で外形は広がらない。
    """
    for axis, name in enumerate('xyz'):
        low = min(cell[axis] for cell in initial.values())
        high = max(cell[axis] for cell in initial.values())
        goal_low = min(cell[axis] for cell in goal)
        goal_high = max(cell[axis] for cell in goal)
        if goal_low < low or goal_high > high:
            return (f'{name} 軸の外形が {low}..{high} から {goal_low}..{goal_high} に広がります。'
                    '1 台ずつの手では外形を広げられません')
    return None
