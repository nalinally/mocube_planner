"""机と机の間に橋を架けて渡る計画 (desk_bridge) と、重心の余裕の計算のテスト."""

import math
from pathlib import Path

from mocube_planner.environment import Environment, load_environment
from mocube_planner.model import load_scenario
from mocube_planner.plan import load_sequence, load_world_cells, static_position
from mocube_planner.terrain import motion_margin, run_sequence, support_margin
import pytest

ROOT = Path(__file__).resolve().parents[1]
GAP = (3, 4)  # 隙間の x


def test_support_margin():
    floor = Environment()
    assert support_margin([(0, 0, 0)], floor) == pytest.approx(0.5)
    ledge = Environment(floor={'x': [0, 0], 'y': [0, 0]})
    assert support_margin([(0, 0, 0), (1, 0, 0)], ledge) == pytest.approx(0.0)
    assert support_margin([(0, 0, 0), (1, 0, 0), (2, 0, 0)], ledge) == pytest.approx(-0.5)
    assert support_margin([(5, 0, 0)], ledge) == -math.inf


def world_run():
    """(環境, 初めの位置, 各手のあとの位置の列) を、机の座標で返す."""
    environment = load_environment(ROOT / 'environments' / 'desk_gap.yaml')
    path = ROOT / 'scenarios' / 'desk_bridge_initial.json'
    cells = load_world_cells(path)
    first = static_position(path)
    # ID の順は load_scenario と同じ (static が ID1、残りは並び順)
    initial = {i: tuple(a + b for a, b in zip(c, first))
               for i, c in load_scenario(path).items()}
    assert set(initial.values()) == cells
    moves = load_sequence(ROOT / 'sequences' / 'desk_bridge_moves.json')
    _, worlds, _ = run_sequence(initial, moves, environment)
    return environment, initial, worlds


def test_crosses_with_margin_one_module_at_a_time():
    environment, initial, worlds = world_run()
    assert set(worlds[-1].values()) == load_world_cells(
        ROOT / 'scenarios' / 'desk_bridge_final.json')
    assert all(c[0] > GAP[1] for c in worlds[-1].values())
    states = [initial] + worlds
    assert min(motion_margin(a, b, environment) for a, b in zip(states, worlds)) > 0.45
    # 隙間の上には、橋の 2 台のほかに同時に 1 台まで
    assert max(sum(c[0] in GAP for c in s.values()) for s in states) == 3


def test_initial_shape_would_fall_if_pushed_across():
    environment, initial, _ = world_run()
    margins = [support_margin([(x + k / 20, y, z) for x, y, z in initial.values()], environment)
               for k in range(6 * 20 + 1)]
    assert margins[0] > 0 and margins[-1] > 0
    assert min(margins) < -0.1
