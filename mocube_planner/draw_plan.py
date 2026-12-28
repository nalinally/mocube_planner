"""
絵を描くと、いちばん似ている 5 台の形を選び、そこへ変形する計画を作って実行するコマンド.

選ぶのは、今の形から x-z 平面の中の手だけで、倒れずに行ける形 (planar.py)。絵の右が x の正、上が z の正。

  ros2 run mocube_planner draw_plan                    # 描く画面を開く
  ros2 run mocube_planner draw_plan cat.png --run sim  # 画像から作って、シミュレータで実行する

今の形 (--initial) は、シナリオの JSON、計画の JSON (その計画を終えた形)、live (/module_states の今の形) の
どれか。計画と絵は --output のフォルダに残す。作った計画は、必ず先に sim_offline で確かめる。
実機での実行 (--run real) には、real.launch.py が動いている必要がある。
実行中に Enter を押すと、全サーボを脱力して終わる (plan_executor)。
"""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from mocube_planner.backends.search import NoSolution
from mocube_planner.commands import EDGE_LENGTH
from mocube_planner.model import load_scenario, STATIC_ID
from mocube_planner.plan import format_step
from mocube_planner.planar import PlanarPlanner, shape_of
from mocube_planner.shape_fit import cell_boxes, fit_shapes, text
from PIL import Image, ImageDraw

SIM_DOMAIN = '77'  # tmux.sh の sim と同じ。実機と混ざらないようにする
CANVAS = 480
PEN = 14
CELL_COLOR = (60, 130, 220)
LIVE_TIMEOUT_S = 10.0
POOR_SCORE = 0.5  # 似ている度合いがこれより低ければ知らせる


def positions_from_live(timeout=LIVE_TIMEOUT_S, count=5):
    """/module_states の今の形を {計画の ID: 座標} で返す. 原点のモジュールを ID1 にする."""
    import rclpy
    from mocube_msgs.msg import Modules, ModuleStates

    online, found = set(), {}

    def on_modules(msg):
        online.clear()
        online.update(m.id for m in msg.modules if m.online)

    def on_states(msg):
        found.clear()
        found.update({s.id: (s.position.x, s.position.y, s.position.z)
                      for s in msg.modules if s.localized})

    rclpy.init()
    node = rclpy.create_node('draw_plan')
    try:
        node.create_subscription(Modules, 'modules', on_modules, 10)
        node.create_subscription(ModuleStates, 'module_states', on_states, 10)
        deadline = time.monotonic() + timeout
        while len(online & set(found)) < count:
            if time.monotonic() > deadline:
                raise ValueError(
                    f'{count} 台の位置が揃いません (揃った ID {sorted(online & set(found))})')
            rclpy.spin_once(node, timeout_sec=0.1)
        return cells_from_positions({i: found[i] for i in online & set(found)})
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def cells_from_positions(positions, tolerance=0.01):
    """実機の {ID: 位置 [m]} を {計画の ID: 座標} にする. 格子点から外れていれば ValueError."""
    cells = []
    for i, position in sorted(positions.items()):
        cell = tuple(round(v / EDGE_LENGTH) for v in position)
        if max(abs(v - c * EDGE_LENGTH) for v, c in zip(position, cell)) > tolerance:
            raise ValueError(f'ID{i} が格子点にいません: {position}')
        cells.append(cell)
    if (0, 0, 0) not in cells or len(set(cells)) != len(cells):
        raise ValueError(f'原点のモジュールが無いか、座標が重なっています: {cells}')
    cells.sort(key=lambda c: c != (0, 0, 0))
    return dict(enumerate(cells, STATIC_ID))


def load_initial(source):
    """今の形の指定 (--initial) を {ID: 座標} にする."""
    if source == 'live':
        return positions_from_live()
    data = json.loads(Path(source).read_text(encoding='utf-8'))
    if 'steps' not in data:
        return load_scenario(source)
    last = data['steps'][-1]['positions'] if data['steps'] else data['initial']
    return {int(i): tuple(c) for i, c in last.items()}


def overlay(image, fit):
    """絵に、当てはめたマスを重ねた画像を返す."""
    base = image.convert('RGB')
    layer = base.copy()
    draw = ImageDraw.Draw(layer)
    line = max(2, max(base.size) // 160)
    for box in cell_boxes(fit):
        draw.rectangle(box, fill=CELL_COLOR, outline=(255, 255, 255), width=line)
    return Image.blend(base, layer, 0.55)


class Session:
    """今の形と、描いた絵から計画を作って保存するまで. 画面にも ROS にも依存しない."""

    def __init__(self, initial, output, size=3, max_group=3, speed_deg=100.0):
        self.planner = PlanarPlanner(initial, size, max_group)
        self.current = shape_of(initial.values())
        self.output = Path(output)
        self.speed_deg = speed_deg

    def candidates(self, image):
        """行ける形を、絵に似ている順に返す (Fit のリスト). 同じ似方なら手数の少ない順."""
        moves = self.planner.shapes
        return sorted(fit_shapes(image, moves), key=lambda f: (-round(f.score, 3), moves[f.shape]))

    def describe(self, fit):
        moves = self.planner.shapes[fit.shape]
        note = '今の形と同じです' if moves == 0 else f'{moves} 手'
        return f'似ている度合い {fit.score * 100:.0f} %、{note}'

    def save(self, image, fit):
        """計画を作り、絵・重ねた絵・計画を新しいフォルダに書く. (計画のパス, 計画) を返す."""
        if fit.shape == self.current:
            raise ValueError('今の形と同じなので、動かす手がありません')
        plan = self.planner.plan(fit.shape, self.speed_deg)
        name = datetime.now().strftime('%Y%m%d_%H%M%S')
        folder = self.output / name
        number = 1
        while folder.exists():
            number += 1
            folder = self.output / f'{name}_{number}'
        folder.mkdir(parents=True)
        image.convert('RGB').save(folder / 'drawing.png')
        overlay(image, fit).save(folder / 'shape.png')
        path = folder / 'plan.json'
        path.write_text(json.dumps(plan, indent=2, ensure_ascii=False), encoding='utf-8')
        return path, plan


def show_window(session):
    """描く画面を開く. (絵, 選んだ形, 'plan' / 'sim' / 'real') を返す. 閉じられたら None."""
    import tkinter as tk
    from tkinter import messagebox
    from PIL import ImageTk

    root = tk.Tk()
    root.title('絵から変形')
    root.resizable(False, False)
    font = ('IPAexGothic', 13)
    canvas = tk.Canvas(root, width=CANVAS, height=CANVAS, bg='white', cursor='pencil',
                       highlightthickness=1, highlightbackground='gray')
    canvas.grid(row=0, column=0, columnspan=5, padx=8, pady=8)
    message = tk.StringVar(value='1 筆でも塗りつぶしでも描けます。右が +x、上が上です')
    tk.Label(root, textvariable=message, font=font).grid(row=1, column=0, columnspan=5)
    state = {'last': None, 'fits': [], 'index': 0, 'photo': None, 'result': None}
    image = Image.new('RGB', (CANVAS, CANVAS), 'white')
    draw = ImageDraw.Draw(image)
    buttons = []

    def refresh():
        ready = bool(state['fits'])
        for button in buttons:
            button.config(state='normal' if ready else 'disabled')
        canvas.delete('all')
        shown = image
        if ready:
            fit = state['fits'][state['index']]
            shown = overlay(image, fit)
            message.set(f"候補 {state['index'] + 1}: {session.describe(fit)}")
        state['photo'] = ImageTk.PhotoImage(shown)
        canvas.create_image(0, 0, image=state['photo'], anchor='nw')

    def press(event):
        state['last'] = (event.x, event.y)
        move(event)

    def move(event):
        if state['last'] is None:
            return
        x0, y0 = state['last']
        x1, y1 = event.x, event.y
        r = PEN // 2
        canvas.create_line(x0, y0, x1, y1, width=PEN, capstyle='round')
        draw.line((x0, y0, x1, y1), fill='black', width=PEN)
        for x, y in ((x0, y0), (x1, y1)):
            draw.ellipse((x - r, y - r, x + r, y + r), fill='black')
        state['last'] = (x1, y1)

    def release(_event):
        state['last'] = None
        try:
            state['fits'] = session.candidates(image)
        except ValueError as error:
            message.set(str(error))
            state['fits'] = []
        state['index'] = 0
        refresh()

    def clear():
        draw.rectangle((0, 0, CANVAS, CANVAS), fill='white')
        state['fits'], state['index'] = [], 0
        message.set('描いてください')
        refresh()

    def following():
        state['index'] = (state['index'] + 1) % len(state['fits'])
        refresh()

    def finish(action):
        fit = state['fits'][state['index']]
        if fit.shape == session.current:
            message.set('今の形と同じなので、動かす手がありません')
            return
        if action == 'real' and not messagebox.askokcancel(
                '実機で実行', '計画を確かめたあと、すぐにサーボが回ります。\n'
                '実機は今の形 (初期形状) に並んでいますか?\n\n'
                '止めるときは、端末で Enter を押すと脱力します。'):
            return
        state['result'] = (image, fit, action)
        root.destroy()

    tk.Button(root, text='消す', font=font, command=clear).grid(row=2, column=0, pady=8)
    for column, (label, command) in enumerate((
            ('次の候補', following),
            ('計画だけ作る', lambda: finish('plan')),
            ('シミュレーション', lambda: finish('sim')),
            ('実機で実行', lambda: finish('real'))), 1):
        button = tk.Button(root, text=label, font=font, command=command, state='disabled')
        button.grid(row=2, column=column, pady=8)
        buttons.append(button)
    canvas.bind('<Button-1>', press)
    canvas.bind('<B1-Motion>', move)
    canvas.bind('<ButtonRelease-1>', release)
    root.mainloop()
    return state['result']


def run_command(command, env=None):
    """端末をそのまま渡して実行し、終了コードを返す. Ctrl+C は相手に任せて、終わるまで待つ."""
    print('$ ' + ' '.join(command), flush=True)
    process = subprocess.Popen(command, env=env)
    while True:
        try:
            return process.wait()
        except KeyboardInterrupt:
            pass


def check_offline(path, origin_id):
    """sim_offline で通しで動かして確かめる. 成功なら True."""
    return run_command(['ros2', 'run', 'mocube_sim', 'sim_offline', str(path),
                        '--origin-id', str(origin_id)]) == 0


def execute(path, action, origin_id):
    """計画を実行し、終了コードを返す."""
    if action == 'sim':
        print('RViz を閉じるか Ctrl+C で終わります', flush=True)
        return run_command(
            ['ros2', 'launch', 'mocube_sim', 'demo.launch.py', f'plan_file:={path}',
             f'origin_id:={origin_id}'],
            env={**os.environ, 'ROS_DOMAIN_ID': SIM_DOMAIN})
    return run_command(['ros2', 'run', 'mocube_planner', 'plan_executor', '--ros-args',
                        '-p', f'plan_file:={path}'])


def confirm_real():
    try:
        answer = input('実機のサーボがすぐに回ります。始めるなら y と Enter: ')
    except EOFError:
        return False
    return answer.strip().lower() == 'y'


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('image', nargs='?', help='絵の画像。省くと、描く画面を開く')
    parser.add_argument('--initial', help='今の形 (既定: 猫 cat_to_dog_initial.json)')
    parser.add_argument('--run', choices=('sim', 'real'),
                        help='画像を渡したとき、計画を作ったあと実行する先')
    parser.add_argument('-o', '--output', default='~/.ros/mocube/drawings',
                        help='計画と絵を残すフォルダ (既定: %(default)s)')
    parser.add_argument('--area-size', type=int, default=3,
                        help='接地してよい幅 [マス]。5 にすると横に 4 台並ぶ形にも行ける')
    parser.add_argument('--max-group', type=int, default=3, help='塊の手の最大の台数')
    parser.add_argument('--speed-deg', type=float, default=100.0, help='回転指令の大きさ [deg]')
    parser.add_argument('--origin-id', type=int, default=int(os.environ.get('ORIGIN_ID') or 1),
                        help='シミュレータで原点に置くモジュールの ID (既定: $ORIGIN_ID か 1)')
    args = parser.parse_args()

    scenarios = Path(get_package_share_directory('mocube_planner')) / 'scenarios'
    try:
        initial = load_initial(args.initial or scenarios / 'cat_to_dog_initial.json')
        session = Session(initial, Path(args.output).expanduser().resolve(), args.area_size,
                          args.max_group, args.speed_deg)
        print(f'今の形:\n{text(session.current)}\n行ける形は {len(session.planner.shapes)} 通り')
        if args.image:
            with Image.open(args.image) as opened:
                image = opened.copy()
            fit, action = session.candidates(image)[0], args.run or 'plan'
        else:
            chosen = show_window(session)
            if chosen is None:
                sys.exit('描かずに閉じました')
            image, fit, action = chosen
        print(f'選んだ形: {session.describe(fit)}\n{text(fit.shape)}')
        if fit.score < POOR_SCORE:
            print('注意: 絵にあまり似ていません。行ける形の中でいちばん近いものを選んでいます')
        path, plan = session.save(image, fit)
    except (ValueError, OSError, NoSolution) as error:
        sys.exit(f'計画を作れません: {error}')
    for number, step in enumerate(plan['steps'], 1):
        print(format_step(number, step))
    print(f'計画: {path}')

    if not check_offline(path, args.origin_id):
        sys.exit('シミュレータで失敗したので、実行しません')
    if action == 'plan':
        return
    if action == 'real' and args.image and not confirm_real():
        sys.exit('実行しませんでした')
    sys.exit(execute(path, action, args.origin_id))


if __name__ == '__main__':
    main()
