"""
絵 (白地に黒い線か、塗りつぶした影) を、x-z 平面のモジュールの形に当てはめる.

絵の右が x の正、上が z の正。大きさと位置は問わず、マスの大きさ・縦横比・位置を変えながら、
絵と形の重なり (IoU = 共通の面積 / どちらかに入る面積) がいちばん大きくなる置き方を探す。
閉じた線の中は塗る。線の絵は、マスと同じ太さまで太らせてから比べる (1 本線の T も T 字の形になる)。
ROS に依存しないので単体テストできる。
"""

from collections import namedtuple

import numpy as np
from PIL import Image
from scipy import ndimage

MASK_SIZE = 72            # 比べるときの絵の長い方の辺 [画素]
MIN_CONTRAST = 40         # これより濃淡の差が小さい絵は、何も描かれていないとみなす
ASPECTS = (0.8, 1.0, 1.25)  # マスの幅 / 高さ
SCALES = 22

# shape: マス (x, z) の集合 (最小が 0)、score: IoU、
# box: 形の左上の x, y とマスの幅・高さ (元の絵の画素)
Fit = namedtuple('Fit', 'shape score box')


def normalize(cells):
    """(x, z) の集まりを、最小が 0 になるようにずらす."""
    cells = list(cells)
    x0, z0 = min(c[0] for c in cells), min(c[1] for c in cells)
    return frozenset((x - x0, z - z0) for x, z in cells)


def all_shapes(count):
    """面でつながった count マスの平面の形をすべて返す (回転や反転は別の形として数える)."""
    shapes = {frozenset([(0, 0)])}
    for _ in range(count - 1):
        shapes = {normalize(shape | {(x + dx, z + dz)})
                  for shape in shapes for x, z in shape
                  for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1))
                  if (x + dx, z + dz) not in shape}
    return shapes


def _threshold(gray):
    """大津の方法のしきい値."""
    counts = np.bincount(gray.ravel(), minlength=256).astype(float)
    levels = np.arange(256)
    weight = np.cumsum(counts)
    total = np.cumsum(counts * levels)
    other = weight[-1] - weight
    with np.errstate(divide='ignore', invalid='ignore'):
        between = weight * other * (total / weight - (total[-1] - total) / other) ** 2
    return int(np.nanargmax(between))


def ink_mask(image):
    """絵を、描いた所が True の配列にする. 何も描かれていなければ ValueError."""
    rgba = image.convert('RGBA')
    white = Image.new('RGBA', rgba.size, 'white')
    gray = np.asarray(Image.alpha_composite(white, rgba).convert('L'))
    if int(gray.max()) - int(gray.min()) < MIN_CONTRAST:
        raise ValueError('絵に何も描かれていません')
    mask = gray <= _threshold(gray)
    border = np.concatenate([mask[0], mask[-1], mask[:, 0], mask[:, -1]])
    if border.mean() > 0.5:
        mask = ~mask  # 暗い地に明るい線
    labels, count = ndimage.label(mask, np.ones((3, 3)))
    if count == 0:
        raise ValueError('絵に何も描かれていません')
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    return (sizes >= 0.01 * sizes.max())[labels]  # 写真のごみを除く


def _prepare(mask):
    """描いた所を切り出して小さくし、すき間を閉じて中を塗る. (配列, 左上の x, y, 縮めた割合)."""
    rows, columns = np.flatnonzero(mask.any(axis=1)), np.flatnonzero(mask.any(axis=0))
    y0, x0 = rows[0], columns[0]
    cut = mask[y0:rows[-1] + 1, x0:columns[-1] + 1]
    ratio = MASK_SIZE / max(cut.shape)
    size = [max(1, round(n * ratio)) for n in cut.shape[::-1]]
    small = np.asarray(Image.fromarray((cut * 255).astype(np.uint8)).resize(
        size, Image.Resampling.BOX)) > 40  # 細い線が消えないよう、低めで残す
    pad = 4
    padded = np.pad(small, pad)
    closed = ndimage.binary_closing(padded, np.ones((3, 3)), iterations=2) | padded
    return ndimage.binary_fill_holes(closed)[pad:-pad, pad:-pad], x0, y0, ratio


def _box_sums(mask, width, height):
    """左上を各画素に置いた width × height の枠の中の、描いた画素の数."""
    total = np.pad(np.cumsum(np.cumsum(mask, axis=0), axis=1), ((1, 0), (1, 0)))
    return (total[height:, width:] - total[:-height, width:]
            - total[height:, :-width] + total[:-height, :-width])


def fit_shapes(image, shapes):
    """絵に shapes (マス (x, z) の集合の並び) を当てはめ、似ている順の Fit のリストを返す."""
    mask, x0, y0, ratio = _prepare(ink_mask(image))
    shapes = [normalize(s) for s in shapes]
    longest = max(mask.shape)
    thickness = 2 * ndimage.distance_transform_edt(np.pad(mask, 1)).max()
    best = {}
    for size in np.geomspace(longest / 5.5, longest, SCALES):
        grow = max(0, int(round((size - thickness) / 2)))
        margin = grow + int(np.ceil(size * 1.2))
        wide = np.pad(mask, margin)
        if grow:
            wide = ndimage.binary_dilation(wide, np.ones((2 * grow + 1, 2 * grow + 1)))
        area = int(wide.sum())
        for aspect in ASPECTS:
            width = max(1, int(round(size * aspect ** 0.5)))
            height = max(1, int(round(size / aspect ** 0.5)))
            sums = _box_sums(wide, width, height)
            for shape in shapes:
                columns = max(x for x, _ in shape) + 1
                rows = max(z for _, z in shape) + 1
                ny = sums.shape[0] - (rows - 1) * height
                nx = sums.shape[1] - (columns - 1) * width
                if ny <= 0 or nx <= 0:
                    continue
                common = np.zeros((ny, nx))
                for x, z in shape:
                    top, left = (rows - 1 - z) * height, x * width
                    common += sums[top:top + ny, left:left + nx]
                scores = common / (area + len(shape) * width * height - common)
                k = int(scores.argmax())
                score = float(scores.flat[k])
                if shape not in best or score > best[shape].score:
                    y, x = divmod(k, nx)
                    best[shape] = Fit(shape, score, (
                        x0 + (x - margin) / ratio, y0 + (y - margin) / ratio,
                        width / ratio, height / ratio))
    return sorted(best.values(), key=lambda fit: -fit.score)


def cell_boxes(fit):
    """当てはめた形の各マスの (左, 上, 右, 下) を、元の絵の画素で返す."""
    left, top, width, height = fit.box
    rows = max(z for _, z in fit.shape) + 1
    return [(left + x * width, top + (rows - 1 - z) * height,
             left + (x + 1) * width, top + (rows - z) * height)
            for x, z in sorted(fit.shape)]


def text(shape):
    """形を文字で描く."""
    columns = max(x for x, _ in shape) + 1
    rows = max(z for _, z in shape) + 1
    return '\n'.join(''.join('■' if (x, z) in shape else '□' for x in range(columns))
                     for z in range(rows - 1, -1, -1))
