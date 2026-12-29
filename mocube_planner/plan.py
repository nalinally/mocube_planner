"""
初期形状と目標形状から計画 (サーボ指令の列の JSON) を作るコマンド.

手の列は Pathfinder で探す。--sequence で手の列を JSON で渡すと、探さずにそれを検査して使う
(塊ごとの手も書ける。Pathfinder は 1 台ずつの手しか探さない)。

--environment で床・溝・障害物 (environment.py の YAML) を渡すと、その中で床に対して動きながら
目標の位置と形に着く手の列にする (backends/terrain_search.py、決まりは terrain.py)。
このときの目標形状は static も含めて床に対する座標で書き、ID1 も床に対して動ける。
計画は今までどおり ID1 が原点の相対的な手で書き、環境と床に対する位置も入れる (mocube_sim が使う)。
初期形状のシナリオに "payload": {"position": [x, y, z], "goal": [x, y, z]} を書くと、物 (1 マスの箱。
terrain.move_payload の決まりで、載せたり挟んだりして運ぶ) を運ぶ先へ運ぶ計画にする。目標形状に - を渡すと、
形は問わない。
物がいくつもあるときや、押して運ぶときは、"payload" の代わりに
"objects": [{"name": 名前, "position": [x, y, z], "goal": [x, y, z]}, ...] を書く
(terrain.move_objects の決まり。goal は省ける)。このときは探索できないので、手の列を --sequence で渡す。

--stable をつけると、接地がずっと 1 つの 3×3 マスに収まり、手の途中も含めて重心が支えの中にある
手の列にする。探すときは Pathfinder の代わりに backends/search.py (塊の手も探す) を使う。
"""

import argparse
import json
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from mocube_planner.backends.pathfinder import PathfinderBackend
from mocube_planner.backends.search import NoSolution, SearchBackend
from mocube_planner.commands import build_plan, MAX_REPLAY_ERROR, replay
from mocube_planner.executor import describe_moves
from mocube_planner.model import load_scenario, unreachable_reason
from mocube_planner.stability import Area, check_state, find_area
from mocube_planner.environment import load_environment
from mocube_planner.backends.terrain_search import TerrainSearchBackend
from mocube_planner import terrain

DEFAULT_PATHFINDER = 'external/modular-robotics/build/Pathfinder'


def format_step(number, step):
    servos = ', '.join(
        f"ID{c['module']}.{c['face']}({c['angle_deg']:+.0f})" for c in step['commands'])
    who = (f"ID{step['module']}" if 'modules' not in step
           else 'ID' + ','.join(map(str, step['modules'])))
    if 'moves' in step:  # 原点の ID1 が動く手。座標は ID1 から見たものなので、床に対して動く台と向きを書く
        return f"{number:3d}: {describe_moves(step['moves'])}  {servos}"
    return f"{number:3d}: {who} {step['from']} -> {step['to']}  {servos}"


def load_sequence(path):
    """
    手の列の JSON を [(ID または ID のタプル, 移動量), ...] にする.

    形: {"moves": [{"modules": [4, 5], "step": [0, 0, 1]}, ...]}。
    ID はシナリオの ID (static が ID1、残りが並び順に ID2, ID3, ...)。
    """
    moves = []
    for move in json.loads(Path(path).read_text(encoding='utf-8'))['moves']:
        group = tuple(int(i) for i in move['modules'])
        moves.append((group[0] if len(group) == 1 else group, tuple(int(v) for v in move['step'])))
    return moves


def load_world_cells(path):
    """シナリオの JSON の座標を、書いたまま (static で原点に寄せずに) 座標の集合で返す."""
    return {tuple(m['position']) for m in json.loads(Path(path).read_text(encoding='utf-8'))['modules']}


def static_position(path):
    modules = json.loads(Path(path).read_text(encoding='utf-8'))['modules']
    return tuple(next(m['position'] for m in modules if m.get('static', False)))


def carry_id(path):
    """
    シナリオで "carry": true のモジュールの ID (load_scenario と同じ振り方). なければ None.

    物を載せるモジュールで、使っている途中の変形として、ずっといちばん高く、真上に何もないようにする。
    """
    modules = json.loads(Path(path).read_text(encoding='utf-8'))['modules']
    order = sorted(range(len(modules)), key=lambda k: not modules[k].get('static', False))
    carried = [i for i, k in enumerate(order, 1) if modules[k].get('carry', False)]
    if len(carried) > 1:
        raise ValueError('carry のモジュールは 1 台までにしてください')
    return carried[0] if carried else None


def load_payload(path):
    """シナリオの "payload" を (初めの座標, 運ぶ先) で返す. なければ (None, None)."""
    data = json.loads(Path(path).read_text(encoding='utf-8')).get('payload')
    if data is None:
        return None, None
    goal = data.get('goal')
    return tuple(data['position']), (tuple(goal) if goal is not None else None)


def load_objects(path):
    """シナリオの "objects" を返す (terrain.move_objects). なければ空."""
    return json.loads(Path(path).read_text(encoding='utf-8')).get('objects', [])


def shift(cells, offset):
    return {tuple(c - o for c, o in zip(cell, offset)) for cell in cells}


def plan_in_environment(args, initial):
    """--environment のとき. 計画 (dict) を返す."""
    origin = static_position(args.initial)
    environment = load_environment(args.environment).shifted(tuple(-v for v in origin))
    world_goal = None if args.final == '-' else shift(load_world_cells(args.final), origin)
    carry = carry_id(args.initial)
    payload, payload_goal = load_payload(args.initial)
    if payload is not None:
        payload = next(iter(shift([payload], origin)))
        payload_goal = next(iter(shift([payload_goal], origin))) if payload_goal else None
    objects = [{**o, **{key: list(next(iter(shift([o[key]], origin))))
                        for key in ('position', 'goal') if key in o}}
               for o in load_objects(args.initial)]
    if objects and (payload is not None or not args.sequence):
        sys.exit('objects は payload と一緒には使えず、--sequence が要ります')
    if carry is not None and payload is None and not objects:
        # 使っている途中の変形: 物を載せるモジュールの上に物を置いて、一緒に確かめる (mocube_sim でも表示する)
        payload = terrain.add(initial[carry], terrain.UP)
    try:
        terrain.check_state(initial, environment, carry)
        if world_goal is not None:
            terrain.check_state(dict(enumerate(sorted(world_goal))), environment)
    except ValueError as error:
        sys.exit(f'初期形状か目標形状が環境に合いません: {error}')
    if args.sequence:
        moves = load_sequence(args.sequence)
    else:
        cells = list(initial.values()) + list(world_goal or ())
        cells += [c for c in (payload, payload_goal) if c is not None]
        planar = len({c[1] for c in cells}) == 1
        margin = 2
        bounds = (
            (min(c[0] for c in cells) - margin, max(c[0] for c in cells) + margin),
            (min(c[1] for c in cells) - (0 if planar else margin),
             max(c[1] for c in cells) + (0 if planar else margin)),
            (0, max(c[2] for c in cells) + margin))
        backend = TerrainSearchBackend(
            environment, bounds, planar=planar, weight=args.weight, log=print, carry=carry,
            payload=payload, payload_goal=payload_goal)
        try:
            moves = backend.find_moves(initial, world_goal)
        except NoSolution as error:
            sys.exit(f'解がありません: {error}')
    try:
        relative, worlds, payloads = terrain.run_sequence(
            initial, moves, environment, carry, payload, [o['position'] for o in objects])
    except ValueError as error:
        sys.exit(f'手の列が環境の中で実行できません: {error}')
    if world_goal is not None and set(worlds[-1].values()) != world_goal:
        sys.exit('手の列が目標の位置と形に着きません')
    if payload_goal is not None and payloads[-1] != payload_goal:
        sys.exit('手の列で物が運ぶ先に着きません')
    for k, thing in enumerate(objects):
        if 'goal' in thing and tuple(payloads[-1][k]) != tuple(thing['goal']):
            sys.exit(f"手の列で {thing['name']} が運ぶ先に着きません: {payloads[-1][k]}")
    margins = [terrain.motion_margin(before, after, environment)
               for before, after in zip([initial] + worlds, worlds)]
    if margins:
        print(f'重心の余裕 (支えの縁までの距離) は最小 {min(margins):.2f} マス '
              f'({margins.index(min(margins)) + 1} 手目)')
    final_origin = worlds[-1][1]
    goal = shift(worlds[-1].values(), final_origin)
    try:
        plan = build_plan(initial, relative, goal, args.speed_deg, check=False)
    except ValueError as error:
        sys.exit(f'手の列が実行できません: {error}')
    plan['environment'] = environment.to_dict()
    if carry is not None:
        plan['carry'] = carry
    if payload is not None:
        plan['payload'] = {'position': list(payload),
                           **({'goal': list(payload_goal)} if payload_goal else {})}
    if objects:
        plan['objects'] = objects
    for step, world, moved_payload in zip(plan['steps'], worlds, payloads):
        step['world_positions'] = dict(world)
        if objects:
            step['objects'] = [list(c) for c in moved_payload]
        elif moved_payload is not None:
            step['payload'] = list(moved_payload)
    return plan


def plan_without_environment(args, initial):
    """環境を渡さないとき (ID1 が床に対して動かない). 計画 (dict) を返す."""
    goal = set(load_scenario(args.final).values())
    area = None
    if args.stable:
        try:
            area = (Area(*args.area, args.area_size, args.area_size) if args.area
                    else find_area([initial.values(), goal], args.area_size))
            check_state(initial, area)
        except ValueError as error:
            sys.exit(f'初期形状が条件を満たしません: {error}')
        try:
            check_state(dict(enumerate(sorted(goal))), area)
        except ValueError as error:
            sys.exit(f'目標形状が条件を満たしません: {error}')
        print(f'接地の範囲: {area}')
    if args.sequence:
        try:
            plan = build_plan(
                initial, load_sequence(args.sequence), goal, args.speed_deg, area)
        except ValueError as error:
            sys.exit(f'手の列が実行できません: {error}')
    elif args.stable:
        backend = SearchBackend(area, max_group=args.max_group, log=print)
        try:
            moves = backend.find_moves(initial, goal)
        except NoSolution as error:
            sys.exit(f'解がありません: {error}')
        plan = build_plan(initial, moves, goal, args.speed_deg, area)
    else:
        reason = unreachable_reason(initial, goal)
        if reason:
            sys.exit(f'解がありません: {reason}')
        moves_dir = args.moves or Path(get_package_share_directory('mocube_planner')) / 'moves'
        backend = PathfinderBackend(args.pathfinder, moves_dir, timeout=args.timeout)
        plan = build_plan(initial, backend.find_moves(initial, goal), goal, args.speed_deg)
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('initial', help='初期形状の JSON')
    parser.add_argument('final', help='目標形状の JSON')
    parser.add_argument('-o', '--output', required=True, help='計画の JSON の出力先')
    parser.add_argument('--speed-deg', type=float, default=100.0, help='回転指令の大きさ [deg]')
    parser.add_argument(
        '--pathfinder',
        default=os.environ.get('MOCUBE_PATHFINDER', DEFAULT_PATHFINDER),
        help='Pathfinder の実行ファイル (既定: $MOCUBE_PATHFINDER、なければ WS 直下からの相対パス)')
    parser.add_argument('--moves', help='動きの定義のフォルダ (既定: パッケージの moves/)')
    parser.add_argument('--timeout', type=float, help='探索の制限時間 [s]')
    parser.add_argument('--sequence', help='探さずに使う手の列の JSON (塊ごとの手も書ける)')
    parser.add_argument(
        '--stable', action='store_true',
        help='接地を 1 つの範囲に収め、手の途中も含めて重心が支えの中にある手だけにする')
    parser.add_argument(
        '--area', type=int, nargs=2, metavar=('X0', 'Y0'),
        help='--stable の接地の範囲の x, y の小さい端 (既定: 初期と目標の接地を含む範囲)')
    parser.add_argument('--area-size', type=int, default=3, help='--stable の接地の範囲の一辺 [マス]')
    parser.add_argument(
        '--max-group', type=int, default=2, help='--stable で探す塊の手の最大の台数')
    parser.add_argument(
        '--environment', help='床・溝・障害物の YAML。座標はシナリオと同じ (床に対して動く計画にする)')
    parser.add_argument(
        '--weight', type=float, default=1.0, help='--environment で探すときの A* の見積もりの重み')
    args = parser.parse_args()

    initial = load_scenario(args.initial)
    plan = (plan_in_environment(args, initial) if args.environment
            else plan_without_environment(args, initial))
    worst = replay(plan)

    Path(args.output).write_text(
        json.dumps(plan, indent=2, ensure_ascii=False), encoding='utf-8')
    for number, step in enumerate(plan['steps'], 1):
        print(format_step(number, step))
    print(f"{len(plan['steps'])} 手、再生誤差は最大 {worst * 1000:.3f} mm")
    if worst > MAX_REPLAY_ERROR:
        sys.exit('再生誤差が大きすぎます: 指令どおりに動いていません')


if __name__ == '__main__':
    main()
