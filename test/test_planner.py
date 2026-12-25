import json
from pathlib import Path

from mocube_planner.backends.pathfinder import parse_scen, PathfinderBackend, to_module_moves
from mocube_planner.backends.search import NoSolution, SearchBackend
from mocube_planner.commands import build_plan, EDGE_LENGTH, replay, servo_commands
from mocube_planner.model import check_move, contacts, load_scenario, unreachable_reason
from mocube_planner.plan import load_sequence
from mocube_planner.stability import Area, find_area
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
INITIAL = PACKAGE / 'scenarios' / 'l_wall_to_floor_initial.json'
FINAL = PACKAGE / 'scenarios' / 'l_wall_to_floor_final.json'
SCEN = PACKAGE / 'results' / 'l_wall_to_floor.scen'
GOLDEN = PACKAGE / 'results' / 'l_wall_to_floor_commands.json'


def l_wall_moves(initial):
    cells, moves = parse_scen(SCEN.read_text(encoding='utf-8'))
    return to_module_moves(initial, cells, moves)


def normalized(plan):
    """JSON の読み書きで変わる tuple と数値キーを揃える."""
    return json.loads(json.dumps(plan))


def test_l_wall_plan_matches_previous_result():
    initial = load_scenario(INITIAL)
    goal = set(load_scenario(FINAL).values())
    plan = build_plan(initial, l_wall_moves(initial), goal)
    assert len(plan['steps']) == 10
    assert normalized(plan) == json.loads(GOLDEN.read_text(encoding='utf-8'))
    assert replay(plan) < 0.001


def test_build_plan_rejects_wrong_goal():
    initial = load_scenario(INITIAL)
    with pytest.raises(ValueError, match='目標形状'):
        build_plan(initial, l_wall_moves(initial), set(initial.values()))


@pytest.mark.parametrize('positions, module, step, message', [
    ({1: (0, 0, 0), 2: (0, 1, 0)}, 1, (1, 0, 0), 'ID1'),
    ({1: (0, 0, 0), 2: (0, 1, 0), 3: (0, 2, 0)}, 2, (0, 1, 0), 'ふさがって'),
    ({1: (0, 0, 0), 2: (0, 1, 0)}, 2, (1, 0, 0), '支え'),
    ({1: (0, 0, 0), 2: (0, 1, 0), 3: (1, 0, 0), 4: (1, 1, 0)}, 2, (1, 1, 0), '1 軸 1 マス'),
])
def test_check_move_rejects(positions, module, step, message):
    with pytest.raises(ValueError, match=message):
        check_move(positions, module, step)


def test_contacts_order_by_axis():
    assert contacts({1: (0, 0, 0), 2: (0, 1, 0), 3: (0, 0, -1)}) == {(1, 2, 1), (3, 1, 2)}


def test_block_to_chair_is_unreachable_one_module_at_a_time():
    initial = load_scenario(PACKAGE / 'scenarios' / 'block_to_chair_initial.json')
    goal = set(load_scenario(PACKAGE / 'scenarios' / 'block_to_chair_final.json').values())
    assert 'y 軸' in unreachable_reason(initial, goal) or 'x 軸' in unreachable_reason(initial, goal)


def test_l_wall_is_not_flagged_unreachable():
    initial = load_scenario(INITIAL)
    assert unreachable_reason(initial, set(load_scenario(FINAL).values())) is None


def test_edge_length_matches_estimator_default():
    assert EDGE_LENGTH == pytest.approx(0.1131)


def test_parse_scen_ignores_color_header():
    text = ('0, 255, 255, 255, 90\n1, 255, 255, 255, 90\n\n'
            '00, 0, 1, 2, 3\n01, 1, 4, 5, 6\n\n*00, 0, 0, 1, 0\n')
    assert parse_scen(text) == ({0: (1, 2, 3), 1: (4, 5, 6)}, [(0, (0, 1, 0))])


def test_backend_reports_missing_binary(tmp_path):
    with pytest.raises(FileNotFoundError, match='build_pathfinder'):
        PathfinderBackend(tmp_path / 'Pathfinder', PACKAGE / 'moves')


def test_servo_commands_cover_contact_beyond_the_destination():
    # ID2 が ID1, ID3 の +x 側を +y へ。ID4 は行き過ぎたときにだけ接する
    positions = {1: (0, 0, 0), 2: (1, 0, 0), 3: (0, 1, 0), 4: (0, 2, 0)}
    assert (4, 5) not in servo_commands({i: c for i, c in positions.items() if i != 4},
                                        2, (0, 1, 0), 100.0)
    assert (2, 5) in servo_commands(positions, 2, (0, 1, 0), 100.0)
    # ID2 が -x 側のときは、相手の b 面のサーボを回す
    positions = {1: (0, 0, 0), 2: (-1, 0, 0), 3: (0, 1, 0), 4: (0, 2, 0)}
    assert (4, 5) in servo_commands(positions, 2, (0, 1, 0), 100.0)


def test_servo_commands_do_not_push_a_module_two_cells_ahead():
    positions = {1: (0, 0, 0), 2: (-1, 0, 0), 3: (0, 1, 0), 4: (0, 2, 0), 5: (-1, 2, 0)}
    assert (4, 5) not in servo_commands(positions, 2, (0, 1, 0), 100.0)


BENCH = PACKAGE / 'scenarios' / 'bench_to_tower_initial.json'
TOWER = PACKAGE / 'scenarios' / 'bench_to_tower_final.json'
BENCH_MOVES = PACKAGE / 'scenarios' / 'bench_to_tower_moves.json'


def test_bench_to_tower_grows_taller_with_group_moves():
    initial = load_scenario(BENCH)
    goal = set(load_scenario(TOWER).values())
    # 1 台ずつの手では高さを伸ばせない
    assert unreachable_reason(initial, goal)
    plan = build_plan(initial, load_sequence(BENCH_MOVES), goal, area=Area(0, -1))
    assert replay(plan) < 1e-6
    lift = plan['steps'][1]
    assert lift['modules'] == [3, 5] and lift['from'] == (2, 0, 0) and lift['to'] == (2, 0, 1)
    assert plan['ground_area'] == {'x': [0, 2], 'y': [-1, 1]}


def test_bench_to_tower_golden_is_stable():
    golden = PACKAGE / 'results' / 'bench_to_tower_commands.json'
    plan = json.loads(golden.read_text(encoding='utf-8'))
    initial = load_scenario(BENCH)
    goal = set(load_scenario(TOWER).values())
    expected = build_plan(initial, load_sequence(BENCH_MOVES), goal, area=Area(0, -1))
    assert plan == normalized(expected)


def test_l_wall_plan_is_stable():
    initial = load_scenario(INITIAL)
    goal = set(load_scenario(FINAL).values())
    build_plan(initial, l_wall_moves(initial), goal, area=find_area([initial.values(), goal]))


def test_search_finds_stable_bench_to_tower():
    initial = load_scenario(BENCH)
    goal = set(load_scenario(TOWER).values())
    area = find_area([initial.values(), goal])
    moves = SearchBackend(area).find_moves(initial, goal)
    plan = build_plan(initial, moves, goal, area=area)
    assert len(plan['steps']) == 4
    assert replay(plan) < 1e-6


def test_search_reports_no_solution_with_single_moves():
    initial = load_scenario(BENCH)
    goal = set(load_scenario(TOWER).values())
    with pytest.raises(NoSolution):
        SearchBackend(find_area([initial.values(), goal]), max_group=1).find_moves(initial, goal)


# 床に ID1 (0,0,0)・ID2 (1,0,0)・ID3 (2,0,0)、ID2 の上に ID4、ID3 の上に ID5
ROW = {1: (0, 0, 0), 2: (1, 0, 0), 3: (2, 0, 0), 4: (1, 0, 1), 5: (2, 0, 1)}


def test_check_move_accepts_a_column_sliding_up():
    check_move(ROW, (3, 5), (0, 0, 1))


def test_check_move_accepts_separate_groups_moving_the_same_way():
    # 床に ID1 を挟んで ID2 と ID3、ID2 の上に ID4、ID1 の上に ID5。{ID2, ID4} と {ID3} を同時に上へ
    u = {1: (0, 0, 0), 2: (-1, 0, 0), 3: (1, 0, 0), 4: (-1, 0, 1), 5: (0, 0, 1)}
    check_move(u, (2, 4, 3), (0, 0, 1))
    assert servo_commands(u, (2, 4, 3), (0, 0, 1), 100.0) == {
        (2, 2): 100.0, (4, 2): 100.0, (1, 2): -100.0, (5, 2): -100.0}


@pytest.mark.parametrize('group, step, message', [
    ((1, 2), (0, 0, 1), 'ID1'),
    ((4, 3), (0, 1, 0), 'の塊'),
    ((2, 3, 4, 5), (0, 0, 1), '支え'),
    ((3, 5), (1, 0, 0), '支え'),
])
def test_check_move_rejects_group(group, step, message):
    with pytest.raises(ValueError, match=message):
        check_move(ROW, group, step)


def test_servo_commands_for_a_group_drive_only_faces_to_the_rest():
    commands = servo_commands(ROW, (3, 5), (0, 0, 1), 100.0)
    # ID2-ID3 と ID4-ID5 の x の面だけ。塊の中の ID3-ID5 の面は回さない
    assert commands == {(2, 2): -100.0, (4, 2): -100.0}


U = PACKAGE / 'scenarios' / 'u_to_t_initial.json'
U_T = PACKAGE / 'scenarios' / 'u_to_t_final.json'
U_MOVES = PACKAGE / 'scenarios' / 'u_to_t_moves.json'


def test_u_to_t_golden_is_stable():
    golden = PACKAGE / 'results' / 'u_to_t_commands.json'
    plan = json.loads(golden.read_text(encoding='utf-8'))
    initial = load_scenario(U)
    goal = set(load_scenario(U_T).values())
    expected = build_plan(initial, load_sequence(U_MOVES), goal, area=Area(-1, -1))
    assert plan == normalized(expected)
    assert replay(expected) < 1e-6
    assert len(expected['steps']) == 4  # 探した 6 手のうち、同じ向きの 2 手ずつを同時の手にまとめた


def test_search_finds_stable_u_to_t():
    initial = load_scenario(U)
    goal = set(load_scenario(U_T).values())
    area = find_area([initial.values(), goal])
    plan = build_plan(initial, SearchBackend(area).find_moves(initial, goal), goal, area=area)
    assert len(plan['steps']) == 6


def test_dog_and_cat_goldens_are_stable():
    scenarios = PACKAGE / 'scenarios'
    for name in ('dog_to_cat', 'cat_to_dog'):
        plan = json.loads(
            (PACKAGE / 'results' / f'{name}_commands.json').read_text(encoding='utf-8'))
        initial = load_scenario(scenarios / f'{name}_initial.json')
        goal = set(load_scenario(scenarios / f'{name}_final.json').values())
        moves = [(tuple(s['modules']) if 'modules' in s else s['module'],
                  tuple(b - a for a, b in zip(s['from'], s['to']))) for s in plan['steps']]
        expected = build_plan(
            initial, moves, goal, area=find_area([initial.values(), goal]))
        assert plan == normalized(expected)
        assert replay(expected) < 1e-6
        assert len(moves) == 4
