"""Compact paper figures with Arial text and portable Computer Modern mathematics."""
import io
import math
import threading
from pathlib import Path

COLORS = {'reference': '#24833b', 'virtual': '#1769b2', 'physical': '#dc7416'}
CAR_STYLES = {'Rcar1': ('-', 'o'), 'Rcar2': ('--', 's'), 'Rcar3': (':', '^')}
GROUPS = {
    'pose': dict(label='三车 XY 轨迹', title='Vehicle trajectories', panels=[], prefixes=['reference', 'virtual', 'physical']),
    'error': dict(label='跟踪误差', title='Tracking errors', panels=[('error_longitudinal_m', r'$e_x\;(\mathrm{m})$'), ('error_lateral_m', r'$e_y\;(\mathrm{m})$'), ('error_heading_rad', r'$e_\theta\;(\mathrm{rad})$')], prefixes=['virtual', 'physical']),
    'speed': dict(label='线速度与角速度', title='Linear and angular speed', panels=[('speed_m_s', r'$v\;(\mathrm{m\,s^{-1}})$'), ('yaw_rate_rad_s', r'$\omega\;(\mathrm{rad\,s^{-1}})$')], prefixes=['reference', 'virtual', 'physical']),
    'control': dict(label='控制量', title='Control inputs', panels=[('linear_command_m_s', r'$u_v\;(\mathrm{m\,s^{-1}})$'), ('steering_command_rad', r'$\delta\;(\mathrm{rad})$'), ('yaw_rate_rad_s', r'$\omega\;(\mathrm{rad\,s^{-1}})$')], prefixes=['virtual', 'physical']),
}
PLOT_LOCK = threading.Lock()
FIGURE_WIDTH_CM = 8.8
FIGURE_SIZE = (FIGURE_WIDTH_CM / 2.54, FIGURE_WIDTH_CM / 2.54 * .75)


def definitions():
    return [dict(id=key, **value) for key, value in GROUPS.items()]


def select_rows(rows, start, end):
    return [row for row in rows if (start is None or row['time_s'] >= start) and (end is None or row['time_s'] <= end)]


def series(rows, field):
    x, y, previous = [], [], None
    for row in rows:
        t, value = row['time_s'], row.get(field)
        if previous is not None and t - previous > .35:
            x.append((t + previous) / 2.)
            y.append(float('nan'))
        x.append(t)
        y.append(value if value is not None and math.isfinite(value) else float('nan'))
        previous = t
    return x, y


def speed_values(rows, prefix, field):
    candidates = {
        'reference': ('reference_' + field, 'virtual_desired_speed_m_s') if field == 'speed_m_s' else ('reference_' + field,),
        'virtual': ('virtual_' + field,),
        'physical': ('physical_' + field,),
    }[prefix]
    values = [dict(time_s=row['time_s'], value=next((row[key] for key in candidates if row.get(key) is not None and math.isfinite(row[key])), None)) for row in rows]
    return series(values, 'value')


def plot_speed(axis, rows, field):
    styles = {'reference': '--', 'virtual': '-', 'physical': '-.'}
    drawn = set()
    for prefix in ('reference', 'virtual', 'physical'):
        xs, ys = speed_values(rows, prefix, field)
        if any(math.isfinite(value) for value in ys):
            axis.plot(xs, ys, color=COLORS[prefix], linewidth=1.3, linestyle=styles[prefix], label=prefix.title(), solid_capstyle='round')
            drawn.add(prefix)
    return drawn


def style_axis(axis, trajectory=False):
    from matplotlib.ticker import MaxNLocator, ScalarFormatter
    for spine in axis.spines.values():
        spine.set_visible(True)
        spine.set_color('#252525')
        spine.set_linewidth(1.1)
    axis.tick_params(which='both', direction='in', top=True, right=True, labeltop=False, labelright=False, length=3., width=.85, labelsize=8., pad=2.)
    axis.grid(True, color='#b9b9b9', linewidth=.6, alpha=.65)
    axis.set_axisbelow(True)
    axis.xaxis.set_major_locator(MaxNLocator(nbins=5 if trajectory else 5))
    axis.yaxis.set_major_locator(MaxNLocator(nbins=4 if trajectory else 3))
    for coordinate in (axis.xaxis, axis.yaxis):
        formatter = ScalarFormatter(useOffset=False, useMathText=True)
        formatter.set_powerlimits((-4, 4))
        coordinate.set_major_formatter(formatter)
    axis.margins(x=.02, y=.14)


def trajectory_axes(figure, car_rows):
    from matplotlib.lines import Line2D
    axis = figure.add_subplot(111)
    figure.subplots_adjust(left=.14, right=.99, bottom=.12, top=.99)
    drawn = set()
    extra_styles = [('-.', 'D'), ('-', 'v'), ('--', 'P'), (':', 'X'), ('-.', 'h')]
    styles = {}
    for index, (car, rows) in enumerate(car_rows.items()):
        style, marker = CAR_STYLES.get(car, extra_styles[index % len(extra_styles)])
        styles[car] = style, marker
        for prefix, color in COLORS.items():
            xs, ys, previous = [], [], None
            for row in rows:
                x, y, t = row.get(prefix + '_x_m'), row.get(prefix + '_y_m'), row['time_s']
                if previous is not None and t - previous > .35:
                    xs.append(float('nan'))
                    ys.append(float('nan'))
                valid = x is not None and y is not None and math.isfinite(x) and math.isfinite(y)
                xs.append(x if valid else float('nan'))
                ys.append(y if valid else float('nan'))
                previous = t
            valid_indices = [i for i, (x, y) in enumerate(zip(xs, ys)) if math.isfinite(x) and math.isfinite(y)]
            if not valid_indices:
                continue
            drawn.add(prefix)
            axis.plot(xs, ys, color=color, linestyle=style, linewidth=1.2, marker=marker, markevery=max(1, len(xs) // 7), markersize=2.5, markerfacecolor='white', markeredgewidth=.55, label=car + ' ' + prefix.title(), solid_capstyle='round')
            if prefix == 'reference' or prefix == 'virtual' and not any(row.get('reference_x_m') is not None for row in rows):
                first, last = valid_indices[0], valid_indices[-1]
                axis.plot(xs[first], ys[first], marker='*', markersize=5., color=color, markeredgecolor='#333333', markeredgewidth=.35, zorder=6)
                axis.plot(xs[last], ys[last], marker='o', markersize=3.3, color=color, markeredgecolor='#333333', markeredgewidth=.35, zorder=6)
    handles = [Line2D([0], [0], color=color, lw=1.4, label=prefix.title()) for prefix, color in COLORS.items()]
    sources=axis.legend(handles=handles,loc='upper right',ncol=3,frameon=False,fontsize=8.,handlelength=1.25,handletextpad=.3,columnspacing=.6,borderaxespad=.3)
    axis.add_artist(sources)
    if styles:
        handles = [Line2D([0], [0], color='#333333', lw=1.1, linestyle=style, marker=marker, markersize=2.5, markerfacecolor='white', label=car) for car, (style, marker) in styles.items()]
        axis.legend(handles=handles,loc='lower right',ncol=min(len(styles), 4),frameon=False,fontsize=8.,handlelength=1.25,handletextpad=.3,columnspacing=.6,borderaxespad=.3)
    style_axis(axis, trajectory=True)
    axis.margins(x=.025,y=.12)
    axis.set_xlabel(r'$X\;(\mathrm{m})$', fontsize=9.,labelpad=1.)
    axis.set_ylabel(r'$Y\;(\mathrm{m})$', fontsize=9.,labelpad=1.)
    axis.set_aspect('equal', adjustable='datalim')
    if not drawn:
        axis.text(.5, .5, 'No valid trajectory samples', transform=axis.transAxes, ha='center', va='center', fontsize=9.)
    return [axis]


def figure_bytes(rows, car, group='error', fmt='svg', start=None, end=None, font_root=None, preview_size=None, speed_source='virtual'):
    if group not in GROUPS or fmt not in ('svg', 'pdf', 'png'):
        raise ValueError('不支持的图形或导出格式')
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import font_manager
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.lines import Line2D
    with PLOT_LOCK:
        if font_root:
            for name in ('Arial.ttf', 'Arial-Bold.ttf'):
                path = Path(font_root) / name
                if path.is_file():
                    font_manager.fontManager.addfont(str(path))
        config = GROUPS[group]
        style = {'font.family': 'Arial', 'font.size': 8.5, 'mathtext.fontset': 'cm', 'axes.labelsize': 9., 'axes.titlesize': 9., 'xtick.labelsize': 8., 'ytick.labelsize': 8., 'legend.fontsize': 8.5, 'axes.linewidth': 1.1, 'pdf.fonttype': 42, 'ps.fonttype': 42, 'svg.fonttype': 'path', 'text.usetex': False, 'axes.unicode_minus': False, 'savefig.facecolor': 'white'}
        with matplotlib.rc_context(style):
            figure = Figure(figsize=FIGURE_SIZE, facecolor='white')
            FigureCanvasAgg(figure)
            if group == 'pose':
                grouped = rows if isinstance(rows, dict) else {car: rows}
                trajectory_axes(figure, {name: select_rows(values, start, end) for name, values in grouped.items()})
                title = 'Vehicle trajectories'
            else:
                selected = select_rows(rows, start, end)
                axes = figure.subplots(len(config['panels']), 1, sharex=True, squeeze=False)[:, 0]
                figure.subplots_adjust(left=.145,right=.985,top=.99,bottom=.12,hspace=.14)
                drawn = set()
                for index, (axis, (field, label)) in enumerate(zip(axes, config['panels'])):
                    any_valid = False
                    if group == 'speed':
                        plotted = plot_speed(axis, selected, field)
                        drawn.update(plotted)
                        any_valid = bool(plotted)
                    else:
                        for prefix in config['prefixes']:
                            xs, ys = series(selected, prefix + '_' + field)
                            if any(math.isfinite(value) for value in ys):
                                axis.plot(xs, ys, color=COLORS[prefix], linewidth=1.3, linestyle='-', label=prefix.title(), solid_capstyle='round')
                                drawn.add(prefix)
                                any_valid = True
                    axis.set_ylabel(label,fontsize=9.,labelpad=1.)
                    style_axis(axis)
                    if not any_valid:
                        axis.text(.5, .5, 'No valid samples', transform=axis.transAxes, ha='center', va='center', color='#555555', fontsize=8.5)
                if selected:
                    left = start if start is not None else selected[0]['time_s']
                    right = end if end is not None else selected[-1]['time_s']
                    axes[-1].set_xlim(left, max(left + .1, right))
                axes[-1].set_xlabel(r'$t\;(\mathrm{s})$',fontsize=9.,labelpad=1.)
                figure.align_ylabels(axes)
                handles = [Line2D([0], [0], color=COLORS[prefix], lw=1.3, label=prefix.title()) for prefix in config['prefixes'] if prefix in drawn]
                if handles:
                    axes[0].legend(handles=handles,loc='upper right',ncol=len(handles),frameon=False,fontsize=8.,handlelength=1.25,handletextpad=.3,columnspacing=.6,borderaxespad=.3)
                title = car + ' | ' + config['title']
            figure.tight_layout(pad=.25, h_pad=.35)
            output = io.BytesIO()
            figure.savefig(output, format=fmt, dpi=600 if fmt == 'png' else 100, facecolor='white', metadata={'Creator': 'CARLA DT experiment records'} if fmt in ('pdf', 'svg') else None)
            figure.clear()
            return output.getvalue()
