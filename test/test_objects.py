"""複数の物を載せる・挟む・押す決まり (terrain.move_objects) のテスト."""

from mocube_planner.environment import Environment
from mocube_planner.terrain import move_objects, PayloadCollision
import pytest

FLOOR = Environment()
STEP_X = (1, 0, 0)
STEP_Z = (0, 0, 1)


def test_push_moves_object():
    assert move_objects({1: (0, 0, 0)}, {1}, STEP_X, [(1, 0, 0)], FLOOR) == [(2, 0, 0)]


def test_untouched_object_stays():
    assert move_objects({1: (0, 0, 0)}, {1}, STEP_X, [(1, 1, 0)], FLOOR) == [(1, 1, 0)]


@pytest.mark.parametrize('objects, environment', [
    ([(1, 0, 0), (2, 0, 0)], FLOOR),
    ([(1, 0, 0)], Environment(boxes=[{'min': [2, 0, 0], 'max': [2, 0, 0]}])),
])
def test_push_into_something_collides(objects, environment):
    with pytest.raises(PayloadCollision):
        move_objects({1: (0, 0, 0)}, {1}, STEP_X, objects, environment)


def test_push_off_the_edge_is_rejected():
    ledge = Environment(boxes=[{'min': [0, 0, 0], 'max': [1, 0, 0]}])
    with pytest.raises(ValueError, match='落ちます'):
        move_objects({1: (0, 0, 1)}, {1}, STEP_X, [(1, 0, 1)], ledge)


def test_pinched_object_is_lifted_and_dropped_object_is_rejected():
    grip = {1: (0, 0, 0), 2: (2, 0, 0), 3: (0, 1, 0)}
    assert move_objects(grip, {1, 2}, STEP_Z, [(1, 0, 0)], FLOOR) == [(1, 0, 1)]
    up = {1: (0, 0, 1), 2: (2, 0, 1), 3: (0, 1, 0)}
    with pytest.raises(ValueError, match='落ちます'):
        move_objects(up, {2}, STEP_X, [(1, 0, 1)], FLOOR)


def test_carried_stack_moves_together():
    objects = [(0, 0, 1), (0, 0, 2)]
    assert move_objects({1: (0, 0, 0)}, {1}, STEP_X, objects, FLOOR) == [(1, 0, 1), (1, 0, 2)]


def test_pinched_object_stays_while_others_move():
    grip = {1: (0, 0, 1), 2: (2, 0, 1), 3: (0, 1, 1), 4: (0, 1, 0)}
    assert move_objects(grip, {4}, STEP_X, [(1, 0, 1)], FLOOR) == [(1, 0, 1)]
