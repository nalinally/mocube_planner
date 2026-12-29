"""
絵を描くと、いちばん似ている 5 台の形を選び、そこへ変形する計画を作って実行するコマンド.

まず、倒れるかどうかを考えずに、5 台の平面の形すべてからいちばん似た形を選ぶ。それが倒れる形か、
今の形から x-z 平面の手で行けない形なら、そのことを示し、行ける形 (planar.py) の中でいちばん似たものを
代わりにする。絵の右が x の正、上が z の正。

  ros2 run mocube_planner draw_plan                    # 描く画面を開く
  ros2 run mocube_planner draw_plan cat.png --run sim  # 画像から作って、シミュレータで実行する

今の形 (--initial) は、シナリオの JSON、計画の JSON (その計画を終えた形)、live (/module_states の今の形) の
どれか。計画と絵は --output のフォルダに残す。作った計画は、必ず先に sim_offline で確かめる。

画面の「実行」は、今の ROS_DOMAIN_ID で動いているもの (real.launch.py の実機か、demo.launch.py の
シミュレータ) で計画を実行する。画面は閉じるまで開いたままで、実行が終わるたびに今の形を
/module_states から読み直すので、続けて描ける。実行中に「全サーボFree」か端末の Enter を押すと、
全サーボを脱力する (plan_executor)。

画像を渡したときは --run で実行先を選ぶ。sim はシミュレータを起動し (--no-launch をつけると、
もう動いているものを使う)、real は real.launch.py が動いている必要がある。
"""

import argparse
from collections import namedtuple
from datetime import datetime
import json
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
import traceback

from ament_index_python.packages import get_package_share_directory
from mocube_planner.backends.search import NoSolution
from mocube_planner.commands import EDGE_LENGTH
from mocube_planner.model import load_scenario, STATIC_ID
from mocube_planner.plan import format_step
from mocube_planner.planar import PlanarPlanner, shape_of, tips_over
from mocube_planner.shape_fit import all_shapes, cell_boxes, fit_shapes, text
from PIL import Image, ImageDraw

SIM_DOMAIN = '77'  # tmux.sh の sim と同じ。実機と混ざらないようにする
# tmux.sh の sim と同じ。demo.launch.py の既定 (0.1) では、受信の時刻によって state_estimator が
# 塊の一部の位置を直し損ね、手が失敗することがある
SIM_IR_RANGE = 0.02
CANVAS = 480
PEN = 14
PANEL = 210
POLL_MS = 50
FONT_SIZE = 13
MIN_SCALE = 0.6  # 画面をこれより小さくはできない
TITLE = 'Draw Planner'
PROMPT = '左の枠内に絵を描いてください'
UNREACHABLE = '現在の形状からは変形できません'
TIPS_OVER = '転倒する形状です'
CELL_COLOR = (60, 130, 220)
BAD_COLOR = (215, 60, 50)
LIVE_TIMEOUT_S = 10.0
POOR_SCORE = 0.5  # 似ている度合いがこれより低ければ知らせる

# best: 絵にいちばん似た形、problem: それを使えない理由 (使えるなら '')、
# usable: 行ける形を絵に似ている順に並べた Fit のリスト (使えるときは先頭が best)
Recognition = namedtuple('Recognition', 'best problem usable')


def positions_from_live(timeout=LIVE_TIMEOUT_S, count=5):
    """
    /module_states の今の形を {計画の ID: 座標} で返す. 原点のモジュールを ID1 にする.

    台数が揃い、全部が格子点に載るまで待つ。timeout 秒たっても揃わなければ ValueError。
    """
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from mocube_msgs.msg import Modules, ModuleStates

    online, found = set(), {}

    def on_modules(msg):
        online.clear()
        online.update(m.id for m in msg.modules if m.online)

    def on_states(msg):
        found.clear()
        found.update({s.id: (s.position.x, s.position.y, s.position.z)
                      for s in msg.modules if s.localized})

    # 画面では別のスレッドから呼ぶので、シグナルは rclpy に触らせない
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('draw_plan')
    try:
        node.create_subscription(Modules, 'modules', on_modules, 10)
        node.create_subscription(ModuleStates, 'module_states', on_states, 10)
        deadline = time.monotonic() + timeout
        while True:
            ready = online & set(found)
            problem = f'{count} 台の位置を取得できません (取得済みの ID: {sorted(ready)})'
            if len(ready) >= count:
                try:
                    return cells_from_positions({i: found[i] for i in ready})
                except ValueError as error:
                    problem = str(error)
            if time.monotonic() > deadline:
                raise ValueError(problem)
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def wait_for_recording(stop, notify, timeout=30.0):
    """
    録画中なら、録画の準備 (/recording/ready) ができるまで待つ. 録画していなければすぐ戻る.

    手を止めているのは move_server なので、ここでは画面に知らせるだけ。
    """
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Bool

    ready = []
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('draw_plan')
    try:
        node.create_subscription(Bool, '/recording/ready', lambda m: ready.append(m.data), 1)
        start = time.monotonic()
        while not stop.is_set() and time.monotonic() - start < timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if ready and ready[-1]:
                return
            if not ready and time.monotonic() - start > 1.0:
                return  # 録画していない
            if ready:
                notify('録画を準備しています')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def cells_from_positions(positions, tolerance=0.01):
    """実機の {ID: 位置 [m]} を {計画の ID: 座標} にする. 格子点から外れていれば ValueError."""
    cells = []
    for i, position in sorted(positions.items()):
        cell = tuple(round(v / EDGE_LENGTH) for v in position)
        if max(abs(v - c * EDGE_LENGTH) for v, c in zip(position, cell)) > tolerance:
            raise ValueError(
                f'ID{i} の位置が格子点から外れています: {tuple(round(v, 3) for v in position)}')
        cells.append(cell)
    if (0, 0, 0) not in cells or len(set(cells)) != len(cells):
        raise ValueError(f'原点のモジュールがないか、座標が重複しています: {cells}')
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


def overlay(image, fit, color=CELL_COLOR):
    """絵に、当てはめたマスを重ねた画像を返す."""
    base = image.convert('RGB')
    layer = base.copy()
    draw = ImageDraw.Draw(layer)
    line = max(2, max(base.size) // 160)
    for box in cell_boxes(fit):
        draw.rectangle(box, fill=color, outline=(255, 255, 255), width=line)
    return Image.blend(base, layer, 0.55)


class Session:
    """今の形と、描いた絵から計画を作って保存するまで. 画面にも ROS にも依存しない."""

    def __init__(self, initial, output, size=5, max_group=4, speed_deg=100.0):
        self.planner = PlanarPlanner(initial, size, max_group)
        self.current = shape_of(initial.values())
        self.output = Path(output)
        self.speed_deg = speed_deg

    def recognize(self, image):
        """
        絵に似た形を選ぶ (Recognition).

        まず倒れるかどうかを考えずに全部の形から選び、使えなければその理由と、代わりの形を返す。
        同じ似方なら、行ける形、手数の少ない形の順に選ぶ。
        """
        moves = self.planner.shapes
        shapes = all_shapes(len(self.planner.initial))
        fits = sorted(fit_shapes(image, shapes),
                      key=lambda f: (-round(f.score, 3), moves.get(f.shape, 1000)))
        best = fits[0]
        problem = ''
        if best.shape not in moves:
            problem = TIPS_OVER if tips_over(best.shape) else UNREACHABLE
        return Recognition(best, problem, [f for f in fits if f.shape in moves])

    def describe(self, fit):
        moves = self.planner.shapes[fit.shape]
        return '現在の形状と同じです' if moves == 0 else f'{moves} 手で変形します'

    def save(self, image, fit, rejected=None):
        """
        計画を作り、絵・重ねた絵・計画を新しいフォルダに書く. (計画のパス, 計画) を返す.

        rejected (使えなかった、絵にいちばん似た形) を渡すと、それを重ねた絵も書く。
        """
        if fit.shape == self.current:
            raise ValueError('現在の形状と同じため、変形は不要です')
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
        if rejected is not None:
            overlay(image, rejected, BAD_COLOR).save(folder / 'rejected.png')
        path = folder / 'plan.json'
        path.write_text(json.dumps(plan, indent=2, ensure_ascii=False), encoding='utf-8')
        return path, plan


def replacement_message(problem):
    return f'{problem}。変形可能な別の形状にします'


def shape_icon(shape, color, size):
    """形だけを描いた正方形の画像を返す."""
    image = Image.new('RGB', (size, size), 'white')
    draw = ImageDraw.Draw(image)
    cell = size // 5
    columns = max(x for x, _ in shape) + 1
    rows = max(z for _, z in shape) + 1
    left, top = (size - columns * cell) // 2, (size - rows * cell) // 2
    for x, z in shape:
        x0, y0 = left + x * cell, top + (rows - 1 - z) * cell
        draw.rectangle((x0, y0, x0 + cell, y0 + cell), fill=color, outline='white', width=2)
    return image


class DrawWindow:
    """
    描く画面. 閉じるまで開いたままで、描いて実行するのを何度でも続けられる.

    make_session は、今の形 ({ID: 座標}) から Session を作る関数。initial が None なら、
    始めの形も /module_states から読む。時間のかかること (今の形を読む、計画を確かめる、実行する) は
    別のスレッドで行い、画面は _poll で結果を受け取る。

    画面の大きさを変えると、中身も合わせて伸び縮みする (scale 倍)。絵 (image) はいつも CANVAS 四方で持つ。
    """

    def __init__(self, make_session, origin_id, initial=None):
        import tkinter as tk
        from tkinter.font import Font
        from mocube_planner.plan_executor import EnterWatcher

        self.make_session = make_session
        self.origin_id = origin_id
        self.session = None
        self.found = None
        self.index = 0
        self.last = None      # 描いている線の端
        self.done = False     # 変形し終えた絵を見せている (次に描き始めるときに消す)
        self.busy = False
        self.closing = False  # Ctrl+C が押された
        self.stop = threading.Event()
        self.results = queue.Queue()  # 別のスレッドから画面への ('text' / 'end', 中身)
        self.enter = EnterWatcher()
        self.photos = []
        self.image = Image.new('RGB', (CANVAS, CANVAS), 'white')
        self.draw = ImageDraw.Draw(self.image)

        self.root = root = tk.Tk()
        root.title(TITLE)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.scale = 1.0
        self.font = font = Font(root, family='IPAexGothic', size=FONT_SIZE)
        self.body = body = tk.Frame(root)
        body.place(relx=0.5, rely=0.5, anchor='center')
        self.canvas = tk.Canvas(body, width=CANVAS, height=CANVAS, bg='white', cursor='pencil',
                                highlightthickness=1, highlightbackground='gray')
        self.canvas.grid(row=0, column=0, padx=8, pady=8)
        panel = tk.Frame(body)
        panel.grid(row=0, column=1, padx=(0, 8), pady=8, sticky='n')
        self.titles = [tk.Label(panel, font=font) for _ in range(2)]
        self.icons = [tk.Label(panel) for _ in range(2)]
        for title, icon in zip(self.titles, self.icons):
            title.pack()
            icon.pack(pady=(0, 12))
        self.message = tk.StringVar()
        # 行数が変わっても画面の大きさが動かないように、高さを決めておく
        self.label = tk.Label(body, textvariable=self.message, font=font, height=4,
                              wraplength=CANVAS + PANEL)
        self.label.grid(row=1, column=0, columnspan=2)
        bar = tk.Frame(body)
        bar.grid(row=2, column=0, columnspan=2, pady=8)
        self.buttons = {}
        for name, command in (('消去', self.clear), ('次の候補', self.following),
                              ('現在の形状を再取得', self.reload),
                              ('計画', lambda: self.start(False)),
                              ('実行', lambda: self.start(True)),
                              ('全サーボFree', self.request_stop)):
            self.buttons[name] = tk.Button(bar, text=name, font=font, command=command)
            self.buttons[name].pack(side='left', padx=3)
        self.canvas.bind('<Button-1>', self.press)
        self.canvas.bind('<B1-Motion>', self.move)
        self.canvas.bind('<ButtonRelease-1>', self.release)

        self.refresh()
        root.update_idletasks()
        self.natural = (body.winfo_reqwidth(), body.winfo_reqheight())
        root.geometry('{}x{}'.format(*self.natural))
        root.minsize(*(round(v * MIN_SCALE) for v in self.natural))
        self.fitted = self.natural  # 中身を合わせ終えた画面の大きさ

        if initial is None:
            self.reload()
        else:
            self.set_session(make_session(initial))
            self.message.set(PROMPT)
            self.refresh()
        root.after(POLL_MS, self._poll)

    def run(self):
        """閉じられるまで画面を出す."""
        def interrupt(_signal, _frame):
            self.closing = True

        previous = signal.signal(signal.SIGINT, interrupt)
        try:
            self.root.mainloop()
        finally:
            signal.signal(signal.SIGINT, previous)

    def close(self):
        if self.busy:
            self.message.set('処理中のため閉じられません。完了後、または全サーボFree後に閉じてください')
            return
        self.root.destroy()

    # ---- 大きさ ----

    def fit_window(self):
        """画面の大きさが変わっていたら、中身をちょうど入る大きさにする."""
        size = (self.root.winfo_width(), self.root.winfo_height())
        if size == self.fitted or min(size) <= 1:
            return
        self.fitted = size
        scale = min(v / n for v, n in zip(size, self.natural))
        while True:
            self._set_scale(scale)
            self.root.update_idletasks()
            needed = (self.body.winfo_reqwidth(), self.body.winfo_reqheight())
            if all(n <= v for n, v in zip(needed, size)) or scale < MIN_SCALE / 2:
                return
            scale *= 0.97  # 余白と文字は倍率どおりには縮まないので、はみ出したら少し縮める

    def _set_scale(self, scale):
        self.scale = scale
        self.font.configure(size=max(1, int(FONT_SIZE * scale)))
        self.label.config(wraplength=round((CANVAS + PANEL) * scale))
        self.canvas.config(width=round(CANVAS * scale), height=round(CANVAS * scale))
        self.refresh()

    # ---- 絵 ----

    def press(self, event):
        if self.busy:
            return
        if self.done:
            self.clear()
        self.last = (event.x / self.scale, event.y / self.scale)
        self.move(event)

    def move(self, event):
        if self.last is None:
            return
        x0, y0 = self.last
        x1, y1 = event.x / self.scale, event.y / self.scale
        r = PEN // 2
        self.canvas.create_line(*(v * self.scale for v in (x0, y0, x1, y1)),
                                width=PEN * self.scale, capstyle='round')
        self.draw.line((x0, y0, x1, y1), fill='black', width=PEN)
        for x, y in ((x0, y0), (x1, y1)):
            self.draw.ellipse((x - r, y - r, x + r, y + r), fill='black')
        self.last = (x1, y1)

    def release(self, _event):
        if self.last is None:
            return
        self.last = None
        self.recognize()

    def clear(self):
        self.draw.rectangle((0, 0, CANVAS, CANVAS), fill='white')
        self.found, self.index, self.done = None, 0, False
        self.message.set(PROMPT)
        self.refresh()

    def recognize(self):
        """今の絵に似た形を選び直して示す."""
        self.found, self.index = None, 0
        if self.session is None:
            self.message.set('現在の形状を取得できません。「現在の形状を再取得」を押してください')
        else:
            try:
                self.found = self.session.recognize(self.image)
                self.describe()
            except ValueError as error:
                self.message.set(str(error))
        self.refresh()

    def following(self):
        self.index = (self.index + 1) % len(self.found.usable)
        self.describe()
        self.refresh()

    def describe(self):
        problem = self.found.problem
        head = (replacement_message(problem) if problem and self.index == 0
                else f'候補 {self.index + 1}')
        self.message.set(f'{head}\n{self.session.describe(self.found.usable[self.index])}')

    def refresh(self):
        from PIL import ImageTk

        found = self.found
        idle = not self.busy
        usable = {'消去': idle, '現在の形状を再取得': idle, '次の候補': idle and found is not None,
                  '計画': idle and found is not None, '実行': idle and found is not None,
                  '全サーボFree': self.busy and not self.stop.is_set()}
        for name, button in self.buttons.items():
            button.config(state='normal' if usable[name] else 'disabled')
        shown = self.image
        side, panel = round(CANVAS * self.scale), round(PANEL * self.scale)
        blank = Image.new('RGB', (panel, panel), 'white')
        rows = [('認識形状', 'black', blank), ('使用する形状', 'black', blank)]
        if found is not None:
            fit = found.usable[self.index]
            shown = overlay(self.image, fit)
            color = BAD_COLOR if found.problem else CELL_COLOR
            # 全文は下の知らせに出る。見出しに入れると、画面の幅からはみ出す
            note = {UNREACHABLE: '変形不可', TIPS_OVER: '転倒'}.get(found.problem)
            rows[0] = (f'認識形状 ({note})' if note else '認識形状',
                       'red3' if found.problem else 'black',
                       shape_icon(found.best.shape, color, panel))
            rows[1] = ('代替形状' if found.problem else '使用する形状', 'black',
                       shape_icon(fit.shape, CELL_COLOR, panel))
        if shown.width != side:
            shown = shown.resize((side, side), Image.LANCZOS)
        self.photos = [ImageTk.PhotoImage(shown)]
        self.canvas.delete('all')
        self.canvas.create_image(0, 0, image=self.photos[0], anchor='nw')
        for title, icon, (label, color, picture) in zip(self.titles, self.icons, rows):
            self.photos.append(ImageTk.PhotoImage(picture))
            title.config(text=label, fg=color)
            icon.config(image=self.photos[-1])

    # ---- 計画と実行 ----

    def set_session(self, session):
        self.session = session
        print(f'今の形:\n{text(session.current)}\n行ける形は {len(session.planner.shapes)} 通り',
              flush=True)

    def reload(self):
        self._work(lambda: self._read_current('', False))

    def start(self, execute):
        fit = self.found.usable[self.index]
        if fit.shape == self.session.current:
            self.message.set('現在の形状と同じため、変形は不要です')
            return
        session, found, image = self.session, self.found, self.image.copy()
        self._work(lambda: self._plan_and_run(session, image, found, fit, execute))

    def request_stop(self):
        if self.busy and not self.stop.is_set():
            self.stop.set()
            self.message.set('全サーボをFreeしています')
            self.refresh()

    def _work(self, function):
        """
        別のスレッドで function を動かす.

        function は (知らせ, 変形したか, 新しい Session) を返す。今の形が分からなくなったら
        Session の代わりに None、前のままでよければ False を返す。
        """
        def body():
            try:
                result = function()
            except (ValueError, OSError, NoSolution) as error:
                result = (f'変形計画を作成できません: {error}', False, False)
            except Exception as error:  # 画面が動いている途中のまま固まらないようにする
                traceback.print_exc()
                result = (f'エラーが発生しました: {error}', False, None)
            self.results.put(('end', result))

        self.busy = True
        self.stop.clear()
        self.message.set('現在の形状を取得しています')
        self.refresh()
        threading.Thread(target=body, daemon=True).start()

    def _read_current(self, message, moved):
        self.results.put(('text', '現在の形状を取得しています'))
        try:
            session = self.make_session(positions_from_live())
        except ValueError as error:
            lines = [message, f'現在の形状を取得できません: {error}',
                     'モジュールの配置を確認し、「現在の形状を再取得」を押してください']
            return '\n'.join(line for line in lines if line), moved, None
        return message or PROMPT, moved, session

    def _plan_and_run(self, session, image, found, fit, execute):
        self.results.put(('text', '変形計画を作成しています'))
        path, _ = make_plan(session, image, found, fit)
        if not check_offline(path, self.origin_id):
            return 'シミュレーションに失敗したため、実行を中止しました', False, False
        if self.stop.is_set() or self.closing:
            return '実行前に中止しました', False, False
        if not execute:
            return f'変形計画を作成しました\n{path}', False, False
        wait_for_recording(self.stop, lambda text: self.results.put(('text', text)))
        if self.stop.is_set() or self.closing:
            return '実行前に中止しました', False, False
        self.results.put(('text', '実行しています'))
        code = execute_stoppable(path, self.stop)
        if self.closing:
            return '', False, None
        if code == 0:
            return self._read_current('変形が完了しました', True)
        if self.stop.is_set():
            return self._read_current('全サーボをFreeしました', False)
        return self._read_current('変形に失敗しました。詳細は端末を確認してください', False)

    def _poll(self):
        self.fit_window()
        if self.enter.pressed():
            self.request_stop()
        while not self.results.empty():
            kind, value = self.results.get()
            if kind == 'text':
                if not self.stop.is_set():
                    self.message.set(value)
                continue
            message, moved, session = value
            self.busy = False
            if session is None:
                self.session = self.found = None
            elif session:
                self.set_session(session)
                if self.image.getextrema() != ((255, 255),) * 3:
                    self.recognize()  # 行ける形と手数が変わるので選び直す
            self.done = moved
            self.message.set(message)
            self.refresh()
        if self.closing and not self.busy:
            self.root.destroy()
            return
        self.root.after(POLL_MS, self._poll)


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


def execute(path, action, origin_id, launch=True):
    """計画を実行し、終了コードを返す. launch が False なら、動いているシミュレータを使う."""
    env = dict(os.environ)
    if action == 'sim':
        env['ROS_DOMAIN_ID'] = SIM_DOMAIN
    if action == 'sim' and launch:
        print('RViz を閉じるか Ctrl+C で終わります', flush=True)
        return run_command(
            ['ros2', 'launch', 'mocube_sim', 'demo.launch.py', f'plan_file:={path}',
             f'origin_id:={origin_id}', f'ir_range:={SIM_IR_RANGE}'],
            env=env)
    return run_command(['ros2', 'run', 'mocube_planner', 'plan_executor', '--ros-args',
                        '-p', f'plan_file:={path}'], env=env)


def execute_stoppable(path, stop):
    """
    今の ROS_DOMAIN_ID で動いているもので計画を実行し、終了コードを返す.

    stop (threading.Event) が立ったら、plan_executor に Enter を送って脱力させる。
    """
    command = ['ros2', 'run', 'mocube_planner', 'plan_executor', '--ros-args',
               '-p', f'plan_file:={path}']
    print('$ ' + ' '.join(command), flush=True)
    process = subprocess.Popen(command, stdin=subprocess.PIPE)
    sent = False
    while True:
        try:
            return process.wait(0.05)
        except subprocess.TimeoutExpired:
            pass
        if stop.is_set() and not sent:
            sent = True
            try:
                process.stdin.write(b'\n')
                process.stdin.flush()
            except BrokenPipeError:
                pass  # ちょうど終わった


def make_plan(session, image, found, fit):
    """選んだ形を端末に示し、計画を作って保存する. (計画のパス, 計画) を返す."""
    if found.problem:
        print(f'絵にいちばん似た形:\n{text(found.best.shape)}\n{replacement_message(found.problem)}')
    print(f'使う形: {session.describe(fit)}\n{text(fit.shape)}')
    if fit.score < POOR_SCORE:
        print('注意: 絵にあまり似ていません。形が違うときは、描き直すか画面で選び直してください')
    path, plan = session.save(image, fit, found.best if found.problem else None)
    for number, step in enumerate(plan['steps'], 1):
        print(format_step(number, step))
    print(f'計画: {path}', flush=True)
    return path, plan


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
    parser.add_argument('--no-launch', action='store_true',
                        help='--run sim のとき、シミュレータを起動せず、もう動いているもの '
                             '(ROS_DOMAIN_ID=77) で実行する。画面の「実行」は、いつも起動しない')
    parser.add_argument('-o', '--output', default='~/.ros/mocube/drawings',
                        help='計画と絵を残すフォルダ (既定: %(default)s)')
    parser.add_argument('--area-size', type=int, default=5,
                        help='接地してよい幅 [マス] (既定: 5)。3 にすると、床に 4 台並ぶ形には行かない')
    parser.add_argument('--max-group', type=int, default=4, help='1 手で動かす最大の台数')
    parser.add_argument('--speed-deg', type=float, default=100.0, help='回転指令の大きさ [deg]')
    parser.add_argument('--origin-id', type=int, default=int(os.environ.get('ORIGIN_ID') or 1),
                        help='シミュレータで原点に置くモジュールの ID (既定: $ORIGIN_ID か 1)')
    args = parser.parse_args()

    scenarios = Path(get_package_share_directory('mocube_planner')) / 'scenarios'
    output = Path(args.output).expanduser().resolve()

    def make_session(initial):
        return Session(initial, output, args.area_size, args.max_group, args.speed_deg)

    source = args.initial or scenarios / 'cat_to_dog_initial.json'
    try:
        if not args.image:
            # live は画面の中で読む。揃わなくても、並べ直して読み直せる
            initial = None if source == 'live' else load_initial(source)
            window = DrawWindow(make_session, args.origin_id, initial)
        else:
            session = make_session(load_initial(source))
            print(f'今の形:\n{text(session.current)}\n'
                  f'行ける形は {len(session.planner.shapes)} 通り')
            with Image.open(args.image) as opened:
                image = opened.copy()
            found = session.recognize(image)
            path, _ = make_plan(session, image, found, found.usable[0])
    except (ValueError, OSError, NoSolution) as error:
        sys.exit(f'計画を作れません: {error}')
    if not args.image:
        window.run()
        return
    action = args.run or 'plan'

    if not check_offline(path, args.origin_id):
        sys.exit('シミュレータで失敗したので、実行しません')
    if action == 'plan':
        return
    if action == 'real' and not confirm_real():
        sys.exit('実行しませんでした')
    sys.exit(execute(path, action, args.origin_id, not args.no_launch))


if __name__ == '__main__':
    main()
