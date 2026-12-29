import json
import subprocess
import sys
import threading

from mocube_planner import draw_plan
from mocube_planner.backends.search import NoSolution
from mocube_planner.commands import EDGE_LENGTH
from mocube_planner.draw_plan import cells_from_positions, load_initial, Session
from mocube_planner.planar import PlanarPlanner, shape_of, tips_over
from mocube_planner.shape_fit import all_shapes, fit_shapes, normalize
from PIL import Image, ImageDraw
import pytest

CAT = {1: (0, 0, 0), 2: (1, 0, 0), 3: (1, 0, 1), 4: (0, 0, 1), 5: (0, 0, 2)}


@pytest.fixture(scope='module')
def planner():
    return PlanarPlanner(CAT)


def shape(*rows):
    """上の段から順に書いた文字を、形にする."""
    return normalize((x, len(rows) - 1 - k) for k, row in enumerate(rows)
                     for x, c in enumerate(row) if c == '#')


def filled(target, cell=60, offset=(70, 40)):
    image = Image.new('RGB', (480, 480), 'white')
    draw = ImageDraw.Draw(image)
    rows = max(z for _, z in target) + 1
    for x, z in target:
        left, top = offset[0] + x * cell, offset[1] + (rows - 1 - z) * cell
        draw.rectangle((left, top, left + cell, top + cell), fill='black')
    return image


def strokes(*lines, width=12, size=480):
    image = Image.new('RGB', (size, size), 'white')
    draw = ImageDraw.Draw(image)
    for line in lines:
        draw.line(line, fill='black', width=width)
    return image


def test_filled_drawing_of_every_shape_is_recognized():
    shapes = all_shapes(5)
    for target in shapes:
        best = fit_shapes(filled(target), shapes)[0]
        assert best.shape == target
        assert best.score > 0.85


@pytest.mark.parametrize('lines, expected', [
    ([(100, 100, 380, 100), (240, 100, 240, 380)], shape('###', '.#.', '.#.')),
    ([(100, 100, 100, 380), (100, 380, 380, 380)], shape('#..', '#..', '###')),
    ([(100, 240, 100, 380), (100, 380, 380, 380), (380, 380, 380, 240)], shape('#.#', '###')),
])
def test_line_drawing(planner, lines, expected):
    assert fit_shapes(strokes(*lines), planner.shapes)[0].shape == expected


def test_outline_is_filled(planner):
    # 猫の輪郭だけを描いた絵
    points = (100, 60, 200, 60, 200, 160, 300, 160, 300, 360, 100, 360, 100, 60)
    assert fit_shapes(strokes(points, width=8), planner.shapes)[0].shape == shape_of(CAT.values())


def test_light_drawing_on_dark_background(planner):
    target = shape('#.#', '###')
    image = Image.eval(filled(target), lambda v: 255 - v)
    assert fit_shapes(image, planner.shapes)[0].shape == target


def test_blank_drawing_is_rejected(planner):
    with pytest.raises(ValueError, match='描かれていません'):
        fit_shapes(Image.new('RGB', (100, 100), 'white'), planner.shapes)


def test_number_of_reachable_shapes(planner):
    shapes = all_shapes(5)
    lines = {shape('#####'), shape('#', '#', '#', '#', '#')}
    assert len(shapes) == 63
    assert sum(tips_over(s) for s in shapes) == 14
    # 倒れない形には、横 1 列と縦 1 列のほかは全部行ける
    assert set(planner.shapes) == {s for s in shapes if not tips_over(s)} - lines


LYING = {1: (0, 0, 0), 2: (-2, 0, 1), 3: (-2, 0, 0), 4: (-1, 0, 1), 5: (-1, 0, 0)}
ON_ONE = {1: (0, 0, 0), 2: (-1, 0, 1), 3: (0, 0, 1), 4: (1, 0, 1), 5: (2, 0, 1)}


@pytest.mark.parametrize('initial, target, moves, last', [
    # 右下の ID1 だけが上がる (2026-12-29 に 3 手になった形)。ID1 から見ると、ほかが下がる
    (LYING, shape('###', '##.'), {'modules': [1], 'step': [0, 0, 1]},
     {1: (0, 0, 0), 2: (-2, 0, 0), 3: (-2, 0, -1), 4: (-1, 0, 0), 5: (-1, 0, -1)}),
    # 床の 1 台 (ID1) の上の 4 台が左へ動く
    (ON_ONE, shape('####', '..#.'), None,
     {1: (0, 0, 0), 2: (-2, 0, 1), 3: (-1, 0, 1), 4: (0, 0, 1), 5: (1, 0, 1)}),
    # ID1 が上の 4 台にいる
    ({1: (0, 0, 0), 2: (-1, 0, 0), 3: (1, 0, 0), 4: (2, 0, 0), 5: (0, 0, -1)},
     shape('####', '..#.'), {'modules': [1, 2, 3, 4], 'step': [-1, 0, 0]},
     {1: (0, 0, 0), 2: (-1, 0, 0), 3: (1, 0, 0), 4: (2, 0, 0), 5: (1, 0, -1)}),
])
def test_one_move_plans(initial, target, moves, last):
    planner = PlanarPlanner(initial)
    assert planner.shapes[target] == 1
    step, = planner.plan(target)['steps']
    assert step.get('moves') == moves
    assert step['positions'] == last


def test_plan_has_the_fewest_moves():
    """同じ形の中の手を総当たりした距離 (どの形から始めても対称) と、計画の手数が同じか."""
    planner = PlanarPlanner(LYING)
    for target, count in planner.shapes.items():
        back = PlanarPlanner(dict(enumerate(((x, 0, z) for x, z in sorted(target)), 1)))
        assert back.shapes[shape_of(LYING.values())] == count


@pytest.mark.parametrize('target, problem', [
    (shape('####', '#...'), '転倒する形状です'),
    (shape('#####'), '現在の形状からは変形できません'),
    (shape('...#', '####'), ''),
])
def test_unusable_shape_is_reported_and_replaced(planner, tmp_path, target, problem):
    session = Session(CAT, tmp_path)
    image = filled(target)
    found = session.recognize(image)
    assert found.best.shape == target
    assert found.problem == problem
    assert found.usable[0].shape in planner.shapes
    assert (found.usable[0].shape == target) == (not problem)
    path, _ = session.save(image, found.usable[0], found.best if problem else None)
    assert (path.parent / 'rejected.png').exists() == bool(problem)


@pytest.mark.parametrize('part', range(4))
def test_every_reachable_shape_gets_a_plan(planner, part):
    targets = sorted((s for s, count in planner.shapes.items() if count), key=sorted)
    for target in targets[part::4]:
        plan = planner.plan(target)  # 途中の安定と積算での再生も確かめる
        last = plan['steps'][-1]['positions']
        assert shape_of(last.values()) == target
        assert last[1] == (0, 0, 0)
        assert all(c[1] == 0 for step in plan['steps'] for c in step['positions'].values())


def test_unreachable_shape():
    with pytest.raises(NoSolution):
        PlanarPlanner(CAT).plan(shape('#####'))


def test_shape_out_of_plane_is_rejected():
    with pytest.raises(ValueError, match='平面'):
        PlanarPlanner({**CAT, 5: (0, 1, 0)})


def test_saved_plan_can_be_the_next_initial(tmp_path):
    session = Session(CAT, tmp_path)
    target = shape('#.#', '###')
    image = filled(target)
    path, plan = session.save(image, session.recognize(image).usable[0])
    assert json.loads(path.read_text(encoding='utf-8'))['steps']
    assert (path.parent / 'drawing.png').exists() and (path.parent / 'shape.png').exists()
    after = load_initial(path)
    assert after == plan['steps'][-1]['positions']
    assert Session(after, tmp_path).current == target


def test_current_shape_is_rejected(tmp_path):
    session = Session(CAT, tmp_path)
    image = filled(shape_of(CAT.values()))
    with pytest.raises(ValueError, match='現在の形状'):
        session.save(image, session.recognize(image).usable[0])
    assert not list(tmp_path.iterdir())


def test_live_positions():
    e = EDGE_LENGTH
    cells = cells_from_positions({3: (0.002, 0, 0), 1: (e, 0, 0), 5: (0, 0, e + 0.003)})
    assert cells[1] == (0, 0, 0)
    assert set(cells.values()) == {(0, 0, 0), (1, 0, 0), (0, 0, 1)}
    with pytest.raises(ValueError, match='格子点'):
        cells_from_positions({1: (0, 0, 0), 2: (e * 1.3, 0, 0)})


@pytest.mark.parametrize('stopped, expected', [(False, 0), (True, 1)])
def test_stop_is_sent_as_enter(monkeypatch, stopped, expected):
    # Enter が届いたら 1、届かなければ 0 で終わる、plan_executor の代わり
    code = ('import select, sys; '
            'sys.exit(1 if select.select([sys.stdin], [], [], 1)[0] else 0)')
    popen = subprocess.Popen
    monkeypatch.setattr(draw_plan.subprocess, 'Popen',
                        lambda _command, **options: popen([sys.executable, '-c', code], **options))
    stop = threading.Event()
    if stopped:
        stop.set()
    assert draw_plan.execute_stoppable('plan.json', stop) == expected


def test_live_shape_with_the_origin_module_on_top(tmp_path):
    # ID1 がいちばん上。推定の座標では、ほかが床の下 (z < 0) にいる
    e = EDGE_LENGTH
    cells = cells_from_positions({
        1: (0, 0, 0), 2: (0, 0, -e), 3: (0, 0, -2 * e), 4: (-e, 0, -2 * e), 5: (e, 0, -2 * e)})
    session = Session(cells, tmp_path)
    assert session.current == shape('.#.', '.#.', '###')
    everywhere = {s for s in all_shapes(5) if not tips_over(s)}
    lines = {shape('#####'), shape('#', '#', '#', '#', '#')}
    assert set(session.planner.shapes) == everywhere - lines
    target = shape('##.', '###')
    plan = session.planner.plan(target)
    assert shape_of(plan['steps'][-1]['positions'].values()) == target
