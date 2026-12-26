"""
環境 (environment.Environment) の中での手: 床に対してどちらが動くかを決め、ぶつからず倒れないか確かめる.

手そのもの (model.check_move) は相対的な動きで、「塊 G を残り R に対して step 動かす」。
床に対しては G が step 動くか、R が -step 動くかのどちらかになる。これを次の決まりで決める
(mocube_sim の World も同じ決まりで動かす)。

  1. 床・障害物に載っているモジュール (接地) が多い側が止まり、少ない側が動く。
     接地が同じなら台数の多い側が止まる。台数も同じなら決まらないので、その手は使わない
  2. 動く側が床・障害物にめり込むなら、代わりに反対側が動く (押し返される)。
     どちらもめり込むなら、その手は使えない

そのうえで、手の前後と途中で、全体の重心を床に落とした点が、載っている面 (底面と上面の重なり) を
すべて囲む凸多角形の中にあることを確かめる (stability と同じ考え。各モジュールの中心に同じ重さ)。
片持ちの強さ (磁石が剥がれないか) は見ていない。

計画 (commands.build_plan) は ID1 が原点の相対座標で書くので、ID1 を含む側が動く手は
「ID1 を含まない側を -step 動かす手」に読み替える (to_relative_move)。サーボ指令は同じになる。
読み替えた手は model.check_move の「同じセルが移動の前後とも支える」を満たさないことがある
(天板が脚の上を滑るとき、支えるセルが途中で入れ替わる) ので、計画では検査せず、積算の再生で確かめる。

carry (物を載せるモジュールの ID) を渡すと、使っている途中の変形として、手の前後と途中で
そのモジュールがいちばん高い位置にいて (ほかのモジュールと同じ高さまではよい)、真上に何もないことも確かめる。

座標はマス単位。ROS に依存しないので単体テストできる。
"""

import math

from mocube_planner.model import add, check_move, moving_ids, STATIC_ID
from mocube_planner.stability import convex_hull, inside, SAMPLES


def _check_relative(positions, group, step):
    """model.check_move を、ID1 の決まり (動かせない) を外して使う."""
    offset = max(positions) + 1
    relabeled = {i + offset: c for i, c in positions.items()}
    check_move(relabeled, tuple(i + offset for i in group), step)


def grounded(positions, ids, environment):
    """ids のうち、床・障害物に載っているモジュールの数."""
    return sum(environment.supported(positions[i]) for i in ids)


def stays_order(positions, group, environment):
    """
    手で動く側の候補を、先に試す順に [(動く ID の集合, 向きの符号), ...] で返す.

    group が少ない側なら [(group, +1), (残り, -1)]。決まらなければ ValueError。
    """
    group = set(group)
    rest = set(positions) - group
    key_group = (grounded(positions, group, environment), len(group))
    key_rest = (grounded(positions, rest, environment), len(rest))
    if key_group == key_rest:
        raise ValueError('接地と台数が両側で同じなので、床に対してどちらが動くか決まりません')
    if key_group < key_rest:
        return [(group, 1), (rest, -1)]
    return [(rest, -1), (group, 1)]


def check_stable(centers, environment, where=''):
    """中心の並び (マス単位) が、載っている面で倒れずに支えられていなければ ValueError."""
    corners = []
    for center in centers:
        for x0, y0, x1, y1 in environment.support_rects(center):
            corners += [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]
    if not corners:
        raise ValueError(f'{where}床・障害物に載っているモジュールがありません')
    n = len(centers)
    point = (sum(c[0] for c in centers) / n, sum(c[1] for c in centers) / n)
    hull = convex_hull(corners)
    if len(hull) < 3:
        raise ValueError(f'{where}支えの面積がありません')
    if not inside(hull, point):
        raise ValueError(f'{where}重心 ({point[0]:.2f}, {point[1]:.2f}) が支えの外にあります')


def support_margin(centers, environment):
    """
    重心を床に落とした点から、支えの凸多角形の縁までのいちばん短い距離 (マス単位) を返す.

    0 なら縁の上 (わずかなずれで倒れる)。支えの外なら負、支えが無ければ -inf。
    """
    corners = [
        (x, y) for center in centers
        for x0, y0, x1, y1 in environment.support_rects(center)
        for x in (x0, x1) for y in (y0, y1)]
    hull = convex_hull(corners)
    if len(hull) < 3:
        return -math.inf
    px, py = (sum(c[k] for c in centers) / len(centers) for k in (0, 1))
    return min(
        ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) / math.dist((ax, ay), (bx, by))
        for (ax, ay), (bx, by) in zip(hull, hull[1:] + hull[:1]))


def motion_margin(before, after, environment):
    """1 手の前後と途中での support_margin の最小. before, after は {ID: 床に対する座標}."""
    return min(
        support_margin(
            [tuple(a + k / SAMPLES * (b - a) for a, b in zip(before[i], after[i]))
             for i in before], environment)
        for k in range(SAMPLES + 1))


def check_carry(centers, carry, where=''):
    """{ID: 中心} で、carry のモジュールがいちばん高く、真上に何もなければよい. だめなら ValueError."""
    top = centers[carry]
    for i, c in centers.items():
        if i == carry:
            continue
        if c[2] > top[2] + 1e-9:
            raise ValueError(f'{where}物を載せる ID{carry} より高いモジュール (ID{i}) があります')
        if abs(c[0] - top[0]) < 1.0 - 1e-9 and abs(c[1] - top[1]) < 1.0 - 1e-9 and c[2] > top[2]:
            raise ValueError(f'{where}物を載せる ID{carry} の上にモジュール (ID{i}) があります')


def resolve_move(positions, module, step, environment, carry=None, payload=None, objects=None):
    """
    床に対して動く側と向きを決め、(動く ID の集合, 床に対する移動量) を返す.

    実行できない (相対的な手として無理、ぶつかる、倒れる、どちらが動くか決まらない) なら ValueError。
    """
    group = moving_ids(module)
    step = tuple(step)
    _check_relative(positions, group, step)
    for ids, sign in stays_order(positions, group, environment):
        world_step = tuple(sign * v for v in step)
        if any(environment.penetrates(add(positions[i], world_step)) for i in ids):
            continue
        if payload is not None:
            try:
                move_payload(positions, ids, world_step, payload, environment)
            except PayloadCollision:
                continue
            except ValueError:
                pass  # 落ちる手は、動く側を決めたあとの move_payload で使えないことになる
        if objects:
            try:
                move_objects(positions, ids, world_step, objects, environment)
            except PayloadCollision:
                continue
            except ValueError:
                pass
        _check_motion(positions, ids, world_step, environment, carry)
        return ids, world_step
    raise ValueError('どちらの側も床・障害物にぶつかって動けません')


def _check_motion(positions, ids, world_step, environment, carry=None):
    check_stable(list(positions.values()), environment, '手の前: ')
    for k in range(1, SAMPLES + 1):
        s = k / SAMPLES
        centers = {
            i: tuple(c + s * d for c, d in zip(p, world_step)) if i in ids else p
            for i, p in positions.items()}
        where = '手の後: ' if k == SAMPLES else f'手の途中 ({s:.2f}): '
        check_stable(list(centers.values()), environment, where)
        if carry is not None:
            check_carry(centers, carry, where)


def apply_move(positions, ids, world_step):
    return {i: add(c, world_step) if i in ids else c for i, c in positions.items()}


def to_relative_move(ids, world_step, all_ids):
    """
    床に対する手を、ID1 を動かさない相対的な手 (ID または ID のタプル, 移動量) にする.

    ID1 を含む側が動くなら、残りを逆向きに動かす手にする。
    """
    ids = set(ids)
    step = tuple(world_step)
    if STATIC_ID in ids:
        ids = set(all_ids) - ids
        step = tuple(-v for v in step)
    group = tuple(sorted(ids))
    return (group[0] if len(group) == 1 else group), step


def check_state(positions, environment, carry=None):
    """形が床・障害物にめり込まず、倒れないことを確かめる. だめなら ValueError."""
    inside_ids = sorted(i for i, c in positions.items() if environment.penetrates(c))
    if inside_ids:
        raise ValueError(f'床・障害物にめり込んでいます: ID {inside_ids}')
    check_stable(list(positions.values()), environment)
    if carry is not None:
        check_carry(positions, carry)


def run_sequence(initial, moves, environment, carry=None, payload=None, objects=None):
    """
    床に対する手の列を確かめて、(相対的な手の列, 各手のあとの床に対する位置の列) を返す.

    moves は [(ID または ID のタプル, 移動量), ...] で、意味は相対的な手 (塊を残りに対して動かす)。
    payload を渡すと物も動かし、各手のあとの物の位置の列も返す (渡さなければ None の列)。
    objects (物の座標の並び) を渡すと、payload の代わりに、各手のあとの全部の物の座標の並びの列を返す。
    """
    positions = dict(initial)
    check_state(positions, environment, carry)
    relative, worlds, payloads = [], [], []
    for number, (module, step) in enumerate(moves, 1):
        try:
            ids, world_step = resolve_move(
                positions, module, step, environment, carry, payload, objects)
            payload = move_payload(positions, ids, world_step, payload, environment)
            if objects:
                objects = move_objects(positions, ids, world_step, objects, environment)
        except ValueError as error:
            raise ValueError(f'{number} 手目 ({module}, {step}): {error}') from None
        relative.append(to_relative_move(ids, world_step, positions))
        positions = apply_move(positions, ids, world_step)
        worlds.append(dict(positions))
        payloads.append(objects if objects else payload)
    return relative, worlds, payloads


# ------------------------------------------------------------
# 物 (小道具): モジュールに載せたり、2 台で挟んだりして運ぶ 1 マスの箱
# ------------------------------------------------------------
#
# 物はモジュールではなく、サーボもラックも無い。1 手ごとに次の決まりで動く (mocube_sim の World も同じ)。
#   1. 向かい合う 2 台のモジュールに x か y の向きで挟まれていて、その 2 台が一緒に動けば、物も一緒に動く
#   2. そうでなければ、下にあるもの (モジュールか床・障害物) と一緒に動く (載っている)
#   3. 挟まれても載ってもいなければ落ちる (その手は使えない)
# モジュールは物にめり込めない。物も床・障害物とモジュールにめり込めない。物の重さは重心に入れない。

UP = (0, 0, 1)


class PayloadCollision(ValueError):
    """物とモジュールか床・障害物がぶつかる (動く側を入れ替えれば動けるかもしれない)."""


def _holders(positions, payload):
    """物を挟んでいるモジュールの組 [(ID, ID), ...]."""
    by_cell = {c: i for i, c in positions.items()}
    pairs = []
    for axis in (0, 1):
        side = tuple(int(axis == k) for k in range(3))
        a = by_cell.get(add(payload, side))
        b = by_cell.get(add(payload, tuple(-v for v in side)))
        if a is not None and b is not None:
            pairs.append((a, b))
    return pairs


def move_payload(positions, ids, world_step, payload, environment):
    """
    手 (床に対して ids が world_step 動く) のあとの物の位置を返す. 物が落ちる・ぶつかるなら ValueError.

    payload は物の格子座標 (None なら何もしない)。
    """
    if payload is None:
        return None
    ids = set(ids)
    moves = None
    for a, b in _holders(positions, payload):
        if (a in ids) and (b in ids):
            moves = True
            break
    if moves is None:
        below = {c: i for i, c in positions.items()}.get(add(payload, tuple(-v for v in UP)))
        if below is not None:
            moves = below in ids
        elif environment.is_static(add(payload, tuple(-v for v in UP))):
            moves = False
        else:
            raise ValueError('物が挟まれても載ってもいないので落ちます')
    if moves:
        after = add(payload, world_step)
        still = {c for i, c in positions.items() if i not in ids}
        if environment.is_static(after) or after in still:
            raise PayloadCollision('物が床・障害物かモジュールにぶつかります')
        return after
    # 物は動かない: 動くモジュールが物に入らないこと
    if any(add(positions[i], world_step) == payload for i in ids):
        raise PayloadCollision('モジュールが物にぶつかります')
    return payload


def payload_supported(positions, payload, environment):
    """物が下のモジュールか床・障害物に載っているか (挟まれているだけではないか)."""
    below = add(payload, tuple(-v for v in UP))
    return below in set(positions.values()) or environment.is_static(below)


# ------------------------------------------------------------
# 複数の物 (objects): payload の決まりに、押して動かすことと、物の上に物が載ることを足したもの
# ------------------------------------------------------------
#
#   1. 挟まれている・載っている・落ちるは payload と同じ。ただし、挟む 2 台がどちらも動かないときも、
#      挟まれている物は落ちない。物の上に載った物は、下の物と一緒に動く
#   2. 止まっている物に、水平に動くモジュールが入るときは、物を押して一緒に 1 マス動かす。
#      押した先が、床・障害物・モジュール・ほかの物でふさがっているか、上下に動くモジュールなら、ぶつかる。
#      挟まれて浮いている物は押せない (ぶつかる)
#   3. 押した先に支えが無ければ落ちる (その手は使えない)


def move_objects(positions, ids, world_step, objects, environment):
    """手 (床に対して ids が world_step 動く) のあとの物の座標の並びを返す. 落ちる・ぶつかるなら ValueError."""
    ids = set(ids)
    objects = [tuple(c) for c in objects]
    by_cell = {c: i for i, c in positions.items()}
    down = tuple(-v for v in UP)
    moves = {}
    hanging = set()  # 挟まれているだけで、下に支えの無い物
    for k in sorted(range(len(objects)), key=lambda k: objects[k][2]):
        cell = objects[k]
        below = add(cell, down)
        if any(a in ids and b in ids for a, b in _holders(positions, cell)):
            moves[k] = True
        elif below in by_cell:
            moves[k] = by_cell[below] in ids
        elif environment.is_static(below):
            moves[k] = False
        elif below in objects:
            moves[k] = moves[objects.index(below)]
        elif any(a not in ids and b not in ids for a, b in _holders(positions, cell)):
            moves[k] = False
            hanging.add(k)
        else:
            raise ValueError('物が挟まれても載ってもいないので落ちます')
    moved = {add(positions[i], world_step) for i in ids}
    after_cells = moved | {c for i, c in positions.items() if i not in ids}
    pushed = [k for k, cell in enumerate(objects) if not moves[k] and cell in moved]
    if pushed and (world_step[2] != 0 or hanging & set(pushed)):
        raise PayloadCollision('モジュールが物にぶつかります')
    after = [add(c, world_step) if moves[k] or k in pushed else c for k, c in enumerate(objects)]
    for k, cell in enumerate(after):
        if cell != objects[k] and (environment.is_static(cell) or cell in after_cells):
            raise PayloadCollision('物が床・障害物かモジュールにぶつかります')
    if len(set(after)) != len(after):
        raise PayloadCollision('物どうしがぶつかります')
    for k in pushed:
        below = add(after[k], down)
        if below not in after_cells and not environment.is_static(below):
            raise ValueError('押した物が落ちます')
    return after
