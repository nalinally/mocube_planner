"""
手の列をサーボ指令の列 (計画) に変換し、mocube_estimator の積算で再生して確かめる.

動くモジュール (または塊) が残りと接触しているすべての面で、同じ相対移動になるようサーボを回す。
赤外線を受けずに行き過ぎたとき (move_server が戻り始めるのは約 1.14 マス) に、止まったピニオンにかみ込まないよう、
2 マス先が空いていれば、そこで接する面のサーボも回しておく。
"""

from mocube_estimator.estimator import Estimator
from mocube_estimator.geometry import DRIVES, FACES, NEGATIVE_FACE, POSITIVE_FACE
from mocube_planner.model import add, check_move, dot, moving_ids, SIDES, STATIC_ID
from mocube_planner.stability import check_motion
import numpy as np

EDGE_LENGTH_MM = 113.1  # state_estimator と move_server の edge_length_mm
# 速さ 10 で 3.5 秒 + 速さ 3 で 3 秒 (計 44 deg·s) で 1 マス (113.1 mm) 進む、として決めた値
SPEED_GAIN_MM = 2.5705  # state_estimator と move_server の speed_gain_mm [mm/s/deg]
EDGE_LENGTH = EDGE_LENGTH_MM / 1000.0
SPEED_GAIN = SPEED_GAIN_MM / 1000.0
MAX_REPLAY_ERROR = 0.001  # [m]


def servo_commands(positions, module, step, speed_deg):
    """
    {(ID, サーボ): 回転指令 [deg]} を返す. 移動の前後と行き過ぎた先で接触する面をすべて回す.

    module は 1 台の ID か、まとめて動かす ID の並び (塊)。塊では、塊と残りの間の面だけを回す。
    """
    group = set(moving_ids(module))
    occupied = {c: i for i, c in positions.items() if i not in group}
    commands = {}
    for module in sorted(group):
        _add_commands(commands, occupied, module, positions[module], step, speed_deg)
    return commands


def _add_commands(commands, occupied, module, source, step, speed_deg):
    """Commands に、module が source から step 動くときに回す、残り (occupied) との面の指令を足す."""
    destination = add(source, step)
    beyond = add(destination, step)
    # 2 マス先にモジュールがいるとき、隣の面のサーボはそのモジュールを押してしまう
    cells = (source, destination) if beyond in occupied else (source, destination, beyond)
    for side in SIDES:
        if dot(side, step) != 0:
            continue
        axis = int(np.flatnonzero(side)[0])
        for cell in cells:
            other = occupied.get(add(cell, side))
            if other is None:
                continue
            lower, upper = (module, other) if side[axis] > 0 else (other, module)
            # lower に対する upper の速度の向き
            relative = -np.array(step) if side[axis] > 0 else np.array(step)
            lower_face, upper_face = POSITIVE_FACE[axis], NEGATIVE_FACE[axis]
            if abs(np.dot(DRIVES[lower_face], relative)) > 0.5:
                key = (lower, lower_face)
                angle = speed_deg * np.dot(DRIVES[lower_face], relative)
            else:
                # upper のサーボは lower を動かすので符号が逆になる
                key = (upper, upper_face)
                angle = -speed_deg * np.dot(DRIVES[upper_face], relative)
            if commands.setdefault(key, float(angle)) != float(angle):
                raise ValueError(f'サーボ {key} への指令が食い違っています')


def build_plan(initial, moves, goal, speed_deg=100.0, area=None, check=True,
               commands=None):
    """
    手の列 [(ID, 移動量), ...] を検査して計画 (JSON にできる dict) にする.

    ID の代わりに ID の並びを書くと、塊をまとめて動かす手になる。その手の 'module' と 'from'/'to' は
    並びの先頭のモジュールのもので、'modules' に塊の全 ID が入る。

    area (stability.Area) を渡すと、各手が接地の範囲と途中も含めた安定の条件を満たすかも確かめ、
    計画に 'ground_area' を入れる。

    check を False にすると model.check_move を省く (terrain で床に対する手として確かめたあと)。
    commands を渡すと、どの手もそのサーボ指令にする (手が 1 つのとき用。無ければ servo_commands で作る)。

    実行できない手が混ざっている、または目標形状に着かないなら ValueError。
    """
    positions = dict(initial)
    duration = EDGE_LENGTH / (SPEED_GAIN * speed_deg)
    steps = []
    for number, (module, step) in enumerate(moves, 1):
        if check:
            check_move(positions, module, step)
        if area is not None:
            try:
                check_motion(positions, module, step, area)
            except ValueError as error:
                raise ValueError(f'{number} 手目: {error}') from None
        turning = commands or servo_commands(positions, module, step, speed_deg)
        group = moving_ids(module)
        lead = group[0]
        source = positions[lead]
        positions = {**positions, **{i: add(positions[i], step) for i in group}}
        steps.append({
            'module': lead,
            **({'modules': list(group)} if len(group) > 1 else {}),
            'from': source,
            'to': positions[lead],
            'duration_s': duration,
            'commands': [
                {'module': m, 'servo': s, 'face': FACES[s], 'angle_deg': a}
                for (m, s), a in sorted(turning.items())
            ],
            'positions': dict(positions),
        })
    if set(positions.values()) != set(goal):
        raise ValueError('手の列が目標形状に着きません')
    plan = {
        'edge_length_mm': EDGE_LENGTH_MM,
        'speed_gain_mm': SPEED_GAIN_MM,
    }
    if area is not None:
        plan['ground_area'] = {'x': [area.x0, area.x1], 'y': [area.y0, area.y1]}
    plan['initial'] = dict(initial)
    plan['steps'] = steps
    return plan


def replay(plan):
    """計画の指令を積算し、各手の後の格子からのずれの最大値 [m] を返す."""
    # 計画では ID1 が原点で動かない (実機の原点のモジュールへは plan_executor が座標で読み替える)
    estimator = Estimator(EDGE_LENGTH, SPEED_GAIN, origin_id=STATIC_ID)
    estimator.anchor_id = STATIC_ID
    estimator.update_modules([(i, True) for i in plan['initial']])
    estimator.set_grid_positions(plan['initial'], 0.0)
    worst = 0.0
    for step in plan['steps']:
        for command in step['commands']:
            estimator.set_servo(command['module'], command['servo'], command['angle_deg'])
        ticks = 1000
        for _ in range(ticks):
            estimator.step(step['duration_s'] / ticks)
        for command in step['commands']:
            estimator.set_servo(command['module'], command['servo'], None)
        for i, cell in step['positions'].items():
            error = np.linalg.norm(estimator.modules[i].position - np.array(cell) * EDGE_LENGTH)
            worst = max(worst, float(error))
    return worst
