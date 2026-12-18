from mocube_planner.backends.search import connected_groups
from mocube_planner.stability import Area, check_motion, check_state, find_area
import pytest

AREA = Area(0, 0)


def test_tower_on_one_cell_is_stable():
    check_state({0: (0, 0, 0), 1: (0, 0, 1), 2: (0, 0, 2)}, AREA)


def test_center_on_the_edge_is_stable():
    # 重心 x = 0.5: 床の 1 台の底面の縁ちょうど
    check_state({0: (0, 0, 0), 1: (0, 0, 1), 2: (1, 0, 1)}, AREA)


def test_overhang_tips_over():
    # 重心 x = 0.75 > 0.5
    with pytest.raises(ValueError, match='重心'):
        check_state({0: (0, 0, 0), 1: (0, 0, 1), 2: (1, 0, 1), 3: (2, 0, 1)}, AREA)


@pytest.mark.parametrize('positions, message', [
    ({0: (0, 0, 0), 1: (0, 0, -1)}, '床より下'),
    ({0: (0, 0, 0), 1: (1, 0, 0), 2: (2, 0, 0), 3: (3, 0, 0)}, '接地の範囲'),
    ({0: (0, 0, 1)}, '床に接している'),
])
def test_check_state_rejects(positions, message):
    with pytest.raises(ValueError, match=message):
        check_state(positions, AREA)


def test_lifting_a_leg_can_tip_over():
    # 床に ID0・ID1、ID1 の上に ID2、その右に ID3。ID1 ごと持ち上げると支えは ID0 だけになり、
    # 重心 x = 1.0 が ID0 の底面 (x <= 0.5) の外
    before = {0: (0, 0, 0), 1: (1, 0, 0), 2: (1, 0, 1), 3: (2, 0, 1)}
    check_state(before, AREA)
    with pytest.raises(ValueError, match='重心'):
        check_motion(before, (1, 2, 3), (0, 0, 1), AREA)


def test_sliding_on_the_floor_keeps_support():
    check_motion({0: (0, 0, 0), 1: (0, 1, 0)}, 1, (1, 0, 0), AREA)


def test_sliding_out_of_the_area_is_rejected():
    with pytest.raises(ValueError, match='接地の範囲'):
        check_motion({0: (0, 0, 0), 1: (2, 1, 0), 2: (1, 1, 0)}, 1, (1, 0, 0), AREA)


def test_find_area_prefers_centered_window():
    area = find_area([{(0, 0, 0), (1, 0, 0), (2, 0, 0), (1, 0, 1)}])
    assert (area.x0, area.x1, area.y0, area.y1) == (0, 2, -1, 1)


def test_find_area_rejects_wide_footprint():
    with pytest.raises(ValueError, match='収まりません'):
        find_area([{(0, 0, 0), (3, 0, 0)}])


def test_connected_groups():
    cells = [(0, 0, 0), (1, 0, 0), (2, 0, 0)]
    assert connected_groups(cells, 2) == {
        frozenset(cells[:2]), frozenset(cells[1:])}
    assert frozenset(cells) in connected_groups(cells, 3)
