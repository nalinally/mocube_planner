"""
計画の JSON を GIF アニメーションにする. ID1 は赤、動くモジュール (塊) は橙で描く.

環境つきの計画 (plan --environment) は、床に対する動きで描き、床・障害物も灰色で描く。
そうでない計画は ID1 が動かない。
"""

import argparse
import json

from matplotlib.animation import FuncAnimation, PillowWriter
import matplotlib.pyplot as plt
from mocube_planner.environment import Environment
from mocube_planner.model import STATIC_ID
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

CUBE_FACES = [
    [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)], [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)],
    [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)], [(0, 1, 0), (1, 1, 0), (1, 1, 1), (0, 1, 1)],
    [(0, 0, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1)], [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)],
]
SUBSTEPS = 6


def world_frames(plan):
    """環境つきの計画の、床に対する位置の frames."""
    before = {int(i): np.array(c, float) for i, c in plan['initial'].items()}
    yield before, set(), 'initial'
    for k, step in enumerate(plan['steps'], 1):
        after = {int(i): np.array(c, float) for i, c in step['world_positions'].items()}
        moving = {i for i in before if not np.array_equal(before[i], after[i])}
        label = 'ID' + ','.join(map(str, sorted(moving)))
        for t in np.linspace(0, 1, SUBSTEPS):
            yield ({i: before[i] + t * (after[i] - before[i]) for i in before},
                   moving, f'move {k}: {label}')
        before = after


def frames(plan):
    if 'environment' in plan:
        yield from world_frames(plan)
        return
    positions = {int(i): np.array(c, float) for i, c in plan['initial'].items()}
    yield dict(positions), set(), 'initial'
    for k, step in enumerate(plan['steps'], 1):
        group = step.get('modules', [step['module']])
        delta = np.array(step['to'], float) - np.array(step['from'], float)
        label = f'ID{group[0]}' if len(group) == 1 else 'ID' + ','.join(map(str, group))
        for t in np.linspace(0, 1, SUBSTEPS):
            yield ({**positions, **{i: positions[i] + t * delta for i in group}},
                   set(group), f'move {k}: {label}')
        for i in group:
            positions[i] = positions[i] + delta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('commands', help='plan コマンドが出力した計画の JSON')
    parser.add_argument('-o', '--output', required=True, help='GIF の出力先')
    args = parser.parse_args()

    with open(args.commands, encoding='utf-8') as f:
        plan = json.load(f)
    all_frames = list(frames(plan))
    all_frames += [all_frames[-1]] * 8
    cells = np.array([list(p) for frame in all_frames for p in frame[0].values()])
    ground = []
    if 'environment' in plan:
        environment = Environment.from_dict(plan['environment'])
        ground = sorted(environment.display_cells(margin=1, around=cells.round().astype(int)))
        cells = np.vstack([cells, np.array(ground, float).reshape(-1, 3)])
    low, high = cells.min(axis=0), cells.max(axis=0) + 1

    figure = plt.figure(figsize=(8, 5) if ground else (5, 5))
    axes = figure.add_subplot(projection='3d')

    def draw(index):
        positions, moving, title = all_frames[index]
        axes.clear()
        for cell in ground:
            polygons = [[np.array(cell) + np.array(v) for v in face] for face in CUBE_FACES]
            axes.add_collection3d(Poly3DCollection(
                polygons, facecolor='#bdbdbd', edgecolor='#999999', linewidth=0.3))
        for module, position in positions.items():
            color = ('#d62728' if module == STATIC_ID
                     else '#ff9f1c' if module in moving else '#8ecae6')
            polygons = [[position + np.array(v) for v in face] for face in CUBE_FACES]
            axes.add_collection3d(Poly3DCollection(
                polygons, facecolor=color, edgecolor='#333333', linewidth=0.5, alpha=0.9))
        axes.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), zlim=(low[2], high[2]),
                 xlabel='x', ylabel='y', zlabel='z', title=title)
        axes.set_box_aspect(high - low)

    animation = FuncAnimation(figure, draw, frames=len(all_frames))
    animation.save(args.output, writer=PillowWriter(fps=6))


if __name__ == '__main__':
    main()
