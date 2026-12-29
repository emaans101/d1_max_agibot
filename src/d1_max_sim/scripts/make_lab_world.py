#!/usr/bin/env python3
"""Write worlds/lab.sdf: a room like our lab, with a big ring of tables and chairs around it.

The sizes are estimates from two photos. Measure the lab, change the numbers below, then run
    python3 src/d1_max_sim/scripts/make_lab_world.py

All sizes are in metres. The robot starts at (0, 0), on the open floor in front of the tables.
x points right and y points to the back wall (the one with the shelves).
"""
import math
import os

# ---------------------------------------------------------------- measure and change these
LEFT, RIGHT = -6.0, 6.0             # side walls
FRONT, BACK = -2.6, 7.8             # wall with the screen, wall with the shelves
TABLE_LENGTH, TABLE_DEPTH, TABLE_HEIGHT = 1.6, 0.7, 0.74
FRONT_ROW_TABLES = 4                # tables side by side in the long row
SIDE_ROW_TABLES = 2                 # tables in each side row, going towards the back wall
FRONT_ROW_Y = 1.8                   # middle of the long row
CHAIRS_PER_TABLE = 2
CHAIR_GAP = 0.25                    # from the table edge to the middle of a seat
DESK_ROW_LENGTH, DESK_DEPTH = 8.0, 0.7            # white desks with monitors at the back wall
BENCH_LENGTH, BENCH_DEPTH, BENCH_HEIGHT = 2.8, 0.7, 0.9   # bench with the robot arms, left wall
# ----------------------------------------------------------------------------------------

BLACK, GREY, WHITE = '.08 .08 .09 1', '.35 .35 .37 1', '.9 .9 .9 1'
WALL, WOOD, PURPLE, BLUE = '.88 .87 .83 1', '.75 .55 .35 1', '.35 .15 .5 1', '.1 .2 .45 1'
WALL_HEIGHT = 1.8                   # lower than the real one, so that you can look in from above
models = []


def part(shape, xyz, colour, yaw=0.0, solid=True):
    """One box (3 sizes) or upright cylinder (radius, height), placed at the middle of the part."""
    if len(shape) == 3:
        geometry = '<box><size>{:.3f} {:.3f} {:.3f}</size></box>'.format(*shape)
    else:
        geometry = '<cylinder><radius>{:.3f}</radius><length>{:.3f}</length></cylinder>'.format(*shape)
    return '{:.3f} {:.3f} {:.3f} 0 0 {:.4f}'.format(*xyz, yaw), geometry, colour, solid


def model(name, x, y, yaw, parts):
    out = [f'  <model name="{name}"><static>true</static>'
           f'<pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose><link name="link">']
    for i, (pose, geometry, colour, solid) in enumerate(parts):
        geometry = f'<pose>{pose}</pose><geometry>{geometry}</geometry>'
        if solid:
            out.append(f'    <collision name="c{i}">{geometry}</collision>')
        out.append(f'    <visual name="v{i}">{geometry}<material><ambient>{colour}</ambient>'
                   f'<diffuse>{colour}</diffuse></material></visual>')
    models.append('\n'.join(out + ['  </link></model>']))


def table(name, x, y, yaw=0.0, colour=BLACK, length=TABLE_LENGTH, depth=TABLE_DEPTH):
    """A folding table: a thin top on two T-shaped legs."""
    parts = [part((length, depth, 0.03), (0, 0, TABLE_HEIGHT - 0.015), colour)]
    for side in (-1, 1):
        x_leg = side * (length / 2 - 0.2)
        parts += [part((0.06, 0.06, TABLE_HEIGHT - 0.03), (x_leg, 0, (TABLE_HEIGHT - 0.03) / 2), GREY),
                  part((0.07, depth - 0.1, 0.05), (x_leg, 0, 0.025), GREY)]
    model(name, x, y, yaw, parts)


def chair(name, x, y, yaw):
    """An office chair on a five-star base. It faces along its own +x."""
    parts = [part((0.03, 0.40), (0, 0, 0.25), BLACK),
             part((0.48, 0.48, 0.07), (0, 0, 0.47), BLACK),
             part((0.05, 0.44, 0.45), (-0.24, 0, 0.76), GREY)]
    for side in (-1, 1):
        parts.append(part((0.26, 0.05, 0.03), (0, side * 0.27, 0.66), BLACK))
        parts.append(part((0.04, 0.04, 0.18), (-0.05, side * 0.27, 0.56), BLACK))
    for i in range(5):
        a = 2 * math.pi * i / 5
        parts.append(part((0.30, 0.04, 0.05), (0.15 * math.cos(a), 0.15 * math.sin(a), 0.07),
                          BLACK, yaw=a))
    model(name, x, y, yaw, parts)


def wobble(i):
    """People never leave chairs perfectly straight."""
    return 0.35 * math.sin(2.4 * i)


def build():
    width, length = RIGHT - LEFT, BACK - FRONT
    middle_x, middle_y, h = (LEFT + RIGHT) / 2, (FRONT + BACK) / 2, WALL_HEIGHT
    for name, x, y, size in (('back', middle_x, BACK + 0.075, (width + 0.3, 0.15, h)),
                             ('front', middle_x, FRONT - 0.075, (width + 0.3, 0.15, h)),
                             ('left', LEFT - 0.075, middle_y, (0.15, length, h)),
                             ('right', RIGHT + 0.075, middle_y, (0.15, length, h))):
        model(f'wall_{name}', x, y, 0, [part(size, (0, 0, h / 2), WALL)])
    model('screen', -1.0, FRONT + 0.05, 0, [part((2.2, 0.08, 1.2), (0, 0, 1.15), BLACK)])

    # The ring of tables: one long row, and a side row at each end towards the back wall.
    n, half = 0, FRONT_ROW_TABLES * TABLE_LENGTH / 2
    for i in range(FRONT_ROW_TABLES):
        x = -half + (i + 0.5) * TABLE_LENGTH
        table(f'table_front_{i}', x, FRONT_ROW_Y)
        for j in range(CHAIRS_PER_TABLE):
            at = x + ((j + 0.5) / CHAIRS_PER_TABLE - 0.5) * TABLE_LENGTH
            if abs(at) < half - TABLE_DEPTH - 0.2:       # no chairs inside the corners
                chair(f'chair_{n}', at, FRONT_ROW_Y + TABLE_DEPTH / 2 + CHAIR_GAP,
                      -math.pi / 2 + wobble(n))
                n += 1
    for side, name in ((-1, 'left'), (1, 'right')):
        x = side * (half - TABLE_DEPTH / 2)
        for i in range(SIDE_ROW_TABLES):
            y = FRONT_ROW_Y + TABLE_DEPTH / 2 + (i + 0.5) * TABLE_LENGTH
            table(f'table_{name}_{i}', x, y, math.pi / 2)
            for j in range(CHAIRS_PER_TABLE):
                at = y + ((j + 0.5) / CHAIRS_PER_TABLE - 0.5) * TABLE_LENGTH
                chair(f'chair_{n}', x + side * (TABLE_DEPTH / 2 + CHAIR_GAP), at,
                      (math.pi if side > 0 else 0) + wobble(n))
                n += 1

    # Back wall: white desks, monitors, chairs, and a shelf above.
    count = max(1, round(DESK_ROW_LENGTH / TABLE_LENGTH))
    desk = DESK_ROW_LENGTH / count
    for i in range(count):
        x, y = -DESK_ROW_LENGTH / 2 + (i + 0.5) * desk, BACK - DESK_DEPTH / 2
        table(f'desk_{i}', x, y, 0, WHITE, desk, DESK_DEPTH)
        model(f'monitor_{i}', x, y + 0.1, 0, [
            part((0.55, 0.04, 0.32), (0, 0, TABLE_HEIGHT + 0.27), BLACK),
            part((0.05, 0.05, 0.12), (0, 0, TABLE_HEIGHT + 0.06), BLACK)])
        chair(f'chair_{n}', x, BACK - DESK_DEPTH - CHAIR_GAP, math.pi / 2 + wobble(n))
        n += 1
    model('shelf', 0, BACK - 0.16, 0, [part((5.5, 0.3, 0.03), (0, 0, 1.45), WHITE),
                                       part((0.5, 0.25, 0.25), (-1.8, 0, 1.59), WOOD),
                                       part((0.7, 0.25, 0.25), (1.2, 0, 1.59), BLUE)])

    # Left wall, near the screen: the bench with two robot arms.
    x, y = LEFT + BENCH_DEPTH / 2, FRONT + BENCH_LENGTH / 2 + 0.1
    arms = []
    for at in (-0.7, 0.7):
        arms += [part((0.09, 0.45), (0, at, BENCH_HEIGHT + 0.22), WHITE),
                 part((0.12, 0.4, 0.12), (0, at + 0.12, BENCH_HEIGHT + 0.48), WHITE)]
    model('robot_arm_bench', x, y, 0, [
        part((BENCH_DEPTH, BENCH_LENGTH, 0.05), (0, 0, BENCH_HEIGHT - 0.025), WOOD),
        part((BENCH_DEPTH - 0.1, BENCH_LENGTH - 0.1, 0.05), (0, 0, 0.3), WOOD)]
        + [part((0.06, 0.06, BENCH_HEIGHT - 0.05), (sx * 0.28, sy * (BENCH_LENGTH / 2 - 0.08),
                                                   (BENCH_HEIGHT - 0.05) / 2), GREY)
           for sx in (-1, 1) for sy in (-1, 0, 1)] + arms)
    # The single table with two chairs near the screen, the banner and the 3D printer.
    table('small_table', -3.6, FRONT + 0.55)
    for j in (-0.4, 0.4):
        chair(f'chair_{n}', -3.6 + j, FRONT + 0.55 + TABLE_DEPTH / 2 + CHAIR_GAP, -math.pi / 2 + wobble(n))
        n += 1
    model('banner', RIGHT - 0.25, FRONT_ROW_Y + 0.6, 0, [
        part((0.03, 0.9, 1.7), (0, 0, 0.9), PURPLE), part((0.3, 0.9, 0.05), (0, 0, 0.025), GREY)])
    model('printer_bench', RIGHT - 0.4, BACK - 0.9, 0, [
        part((0.7, 1.2, 0.05), (0, 0, 0.75), WOOD), part((0.6, 1.1, 0.7), (0, 0, 0.36), WOOD),
        part((0.45, 0.45, 0.5), (0, 0, 1.03), GREY)])
    return n


def main():
    folder = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'worlds')
    with open(os.path.join(folder, 'blank.sdf')) as f:
        empty = f.read()
    chairs = build()
    end = empty.rindex('</world>')
    path = os.path.normpath(os.path.join(folder, 'lab.sdf'))
    with open(path, 'w') as f:
        f.write(empty[:end] + '\n'.join(models) + '\n' + empty[end:])
    print(f'Wrote {path}: {RIGHT - LEFT:.1f} x {BACK - FRONT:.1f} m, {chairs} chairs')


if __name__ == '__main__':
    main()
