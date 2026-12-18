"""
初期形状と目標形状から計画 (サーボ指令の列の JSON) を作るコマンド.

手の列は Pathfinder で探す。--sequence で手の列を JSON で渡すと、探さずにそれを検査して使う
(塊ごとの手も書ける。Pathfinder は 1 台ずつの手しか探さない)。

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
from mocube_planner.model import load_scenario, unreachable_reason
from mocube_planner.stability import Area, check_state, find_area

DEFAULT_PATHFINDER = 'external/modular-robotics/build/Pathfinder'


def format_step(number, step):
    servos = ', '.join(
        f"ID{c['module']}.{c['face']}({c['angle_deg']:+.0f})" for c in step['commands'])
    who = (f"ID{step['module']}" if 'modules' not in step
           else 'ID' + ','.join(map(str, step['modules'])))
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
    args = parser.parse_args()

    initial = load_scenario(args.initial)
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
