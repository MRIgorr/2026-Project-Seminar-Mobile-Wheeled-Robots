import argparse
import csv
import json
from pathlib import Path


def load_runs(series, count):
    folders = sorted(path for path in series.glob('run_[0-9][0-9]') if path.is_dir())
    if len(folders) < count:
        raise ValueError(f'{series}: ожидалось {count} проездов, найдено {len(folders)}')
    folders = folders[:count]

    runs = []
    reference_goals = None
    for folder in folders:
        report = json.loads((folder / 'result.json').read_text(encoding='utf-8'))
        goals = [(goal['x'], goal['y']) for goal in report['goals']]
        if reference_goals is None:
            reference_goals = goals
        elif goals != reference_goals:
            raise ValueError(f'{folder}: точки отличаются от первого проезда')

        with (folder / 'trajectory.csv').open(encoding='utf-8', newline='') as file:
            positions = [(float(row['x_m']), float(row['y_m'])) for row in csv.DictReader(file)]
        if not positions:
            raise ValueError(f'{folder}: нет записанной истинной траектории')
        runs.append((positions, report['success']))
    return runs, reference_goals


def draw(series, map_yaml, output, count=5):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.transforms import Affine2D
    from PIL import Image
    import yaml

    runs, goals = load_runs(series, count)
    config = yaml.safe_load(map_yaml.read_text(encoding='utf-8'))
    map_path = map_yaml.parent / config['image']
    with Image.open(map_path) as source:
        image = source.convert('L')

    width = image.width * config['resolution']
    height = image.height * config['resolution']
    x0, y0, yaw = config['origin']
    map_to_world = Affine2D().rotate(yaw).translate(x0, y0)
    corners = map_to_world.transform([(0, 0), (width, 0), (0, height), (width, height)])
    bounds = [*corners, *goals]
    for positions, _ in runs:
        bounds.extend(positions)
    world_x, world_y = zip(*bounds)
    xlim = min(world_x), max(world_x)
    ylim = min(world_y), max(world_y)

    if count <= 3:
        figure = plt.figure(figsize=(4.8 * count, 5.3), layout='constrained')
        grid = figure.add_gridspec(2, count, height_ratios=(1, 0.12))
        panels = tuple(grid[0, column] for column in range(count))
    else:
        figure = plt.figure(figsize=(14, 10), layout='constrained')
        grid = figure.add_gridspec(3, 6, height_ratios=(1, 1, 0.12))
        panels = (grid[0, :2], grid[0, 2:4], grid[0, 4:], grid[1, 1:3], grid[1, 3:5])
    goal_x, goal_y = zip(*goals)
    for index, (panel, (positions, success)) in enumerate(zip(panels, runs), start=1):
        ax = figure.add_subplot(panel)
        ax.imshow(image, cmap='gray', vmin=0, vmax=255, origin='upper',
                  extent=(0, width, 0, height), transform=map_to_world + ax.transData,
                  interpolation='nearest')
        actual_x, actual_y = zip(*positions)
        target_line, = ax.plot(goal_x, goal_y, '--', color='#b95013', linewidth=1.5,
                               label='Заданный маршрут', zorder=2)
        actual_line, = ax.plot(actual_x, actual_y, color='#075c9e', linewidth=2.1,
                               label='Истинная траектория', zorder=3)
        markers = ax.scatter(goal_x, goal_y, color='#f6ad3b', edgecolor='#683100', s=32,
                             label='Цели', zorder=4)
        for number, (x, y) in enumerate(goals, start=1):
            ax.annotate(str(number), (x, y), xytext=(5, 5), textcoords='offset points',
                        fontsize=9, weight='bold', zorder=5)
        ax.set_title(f'Проезд {index}' + ('' if success else ' · неуспешный'))
        ax.set(xlim=xlim, ylim=ylim, xlabel='X, м', ylabel='Y, м')
        ax.set_aspect('equal')

    legend_ax = figure.add_subplot(grid[-1, :])
    legend_ax.set_axis_off()
    legend_ax.legend(handles=(actual_line, target_line, markers), loc='center', ncol=3, frameon=False)
    figure.suptitle('Траектории робота', fontsize=17)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=240)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description='Построить GT-траектории на карте Webots.')
    parser.add_argument('--series', required=True, type=Path, help='Папка с run_01 … run_05')
    parser.add_argument('--map', required=True, type=Path, dest='map_yaml', help='YAML карты')
    parser.add_argument('--runs', type=int, choices=range(1, 6), default=5,
                        help='Число первых проездов для графика')
    parser.add_argument('--output', type=Path, help='Путь к PNG, по умолчанию внутри папки серии')
    args = parser.parse_args()
    output = args.output or args.series / 'trajectories.png'
    try:
        draw(args.series, args.map_yaml, output, args.runs)
    except ImportError as error:
        parser.exit(1, f'{error}. В Ubuntu установи python3-matplotlib и python3-yaml.\n')
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f'{error}\n')
    print(output.resolve())


if __name__ == '__main__':
    main()
