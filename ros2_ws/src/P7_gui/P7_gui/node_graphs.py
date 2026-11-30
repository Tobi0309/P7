"""Resource history of the stack nodes and the matplotlib graphs of the 'Nodes' tab.

History keeps one ring buffer per (node name, pid) plus one for the per-PID totals. The plot classes own
their Line2D objects and only call set_data / set_xlim / set_ylim on a refresh, so a redraw never clears
an axes. They draw into any matplotlib gridspec, which lets the live Qt canvases and the PNG export
share the same code.
"""

import collections
import time

import numpy as np
from matplotlib.ticker import FuncFormatter, MaxNLocator

SAMPLE_SECONDS = 2.0  # NodesWidget refresh period
HISTORY_SECONDS = 3600.0
MAX_SAMPLES = int(HISTORY_SECONDS / SAMPLE_SECONDS)  # 1800 samples = 1 h per node
WINDOWS = (('Last 2 min', 120.0), ('Last 10 min', 600.0), ('Last 1 h', HISTORY_SECONDS))
DEFAULT_WINDOW = 1

# Categorical slots in fixed order; a series keeps its slot while it is shown.
SERIES = ('#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300', '#6250d6', '#e34948')
MAX_SERIES = len(SERIES)
OTHER = '#b0b0b0'
CPU_COLOR, RAM_COLOR, GPU_COLOR = SERIES[0], SERIES[1], SERIES[5]
INK, MUTED, GRID, DEAD = '#222222', '#6b6b6b', '#e6e6e6', '#d62728'
STACK_TOP = 7  # stacked CPU: the 7 busiest processes, the rest folds into "other"

T, CPU, RAM, GPU_MB, GPU_PCT = range(5)  # columns of History.array()
EMPTY = np.zeros((0, 5))


def clock(seconds, _position=None):
    seconds = max(0, int(round(seconds)))
    hours, rest = divmod(seconds, 3600)
    return f'{hours}:{rest // 60:02d}:{rest % 60:02d}' if hours else f'{rest // 60}:{rest % 60:02d}'


def short(name):
    return name.rsplit('/', 1)[-1] or name


def label(key):
    return f'{short(key[0])} ({key[1]})'


class History:
    def __init__(self, max_samples=MAX_SAMPLES):
        self.start = time.monotonic()
        self.max_samples = max_samples
        self.clear()

    def clear(self):
        self.nodes = {}  # (name, pid) -> deque of (t, cpu, ram, gpu_mb, gpu_pct)
        self.status = {}  # (name, pid) -> last table status, 'gone' once it left the registry
        self.totals = collections.deque(maxlen=self.max_samples)  # (t, cpu, ram, gpu_mb), each PID once
        self.per_pid = collections.deque(maxlen=self.max_samples)  # {pid: cpu}, aligned with totals
        self.pid_names = {}  # pid -> node names hosted by it
        self.cache = {}

    def now(self):
        return time.monotonic() - self.start

    def record(self, rows, totals):
        t = self.now()
        per_pid, present = {}, set()
        for r in rows:
            if r['pid'] is None:
                continue
            key = (r['node'], r['pid'])
            present.add(key)
            if r['cpu'] is not None:
                buffer = self.nodes.get(key)
                if buffer is None:
                    buffer = self.nodes[key] = collections.deque(maxlen=self.max_samples)
                buffer.append((t, r['cpu'], r['ram'], r['gpu_mb'] or 0.0, r['gpu_pct'] or 0.0))
                per_pid.setdefault(r['pid'], r['cpu'])  # nodes sharing a PID all report the process CPU
                self.pid_names.setdefault(r['pid'], set()).add(r['node'])
            if key in self.nodes:
                self.status[key] = r['status']
        for key in self.nodes:
            if key not in present:
                self.status[key] = 'gone'
        self.totals.append((t, float(totals[0]), float(totals[1]), float(totals[2])))
        self.per_pid.append(per_pid)
        self.cache = {}

    def keys(self):
        return sorted(self.nodes)

    def array(self, key):
        if key not in self.cache:
            buffer = self.nodes.get(key)
            self.cache[key] = np.array(buffer, dtype=float) if buffer else EMPTY
        return self.cache[key]

    def total_array(self):
        if 'totals' not in self.cache:
            self.cache['totals'] = np.array(self.totals, dtype=float) if self.totals else np.zeros((0, 4))
        return self.cache['totals']

    def uses_gpu(self, key):
        data = self.array(key)
        return bool(data.size and data[:, GPU_MB].max() > 0)

    def latest_cpu(self, key):
        data = self.array(key)
        return data[-1, CPU] if data.size else -1.0

    def pid_label(self, pid):
        names = sorted(short(n) for n in self.pid_names.get(pid, ()))
        if not names:
            return str(pid)
        return (names[0] if len(names) == 1 else f'{names[0]} +{len(names) - 1}') + f' ({pid})'

    def rows_long(self):
        """History in long format: (t, node, pid, cpu, ram, gpu_mb, gpu_pct), sorted by time."""
        rows = [(s[0], key[0], key[1]) + s[1:] for key, buffer in self.nodes.items() for s in buffer]
        rows.sort(key=lambda r: (r[0], r[1], r[2]))
        return rows

    def window(self, length):
        """x limits for a window of `length` seconds ending now; at least 30 s wide."""
        now = self.now()
        low = max(0.0, now - length)
        return low, max(now, low + 30.0)


# ---------------------------------------------------------------------------------------------- axes
def style(ax, ylabel, small=False):
    size = 6 if small else 8
    ax.set_ylabel(ylabel, fontsize=size, color=MUTED)
    ax.tick_params(labelsize=size, colors=MUTED, length=2)
    ax.grid(True, axis='y', color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color('#bdbdbd')
    ax.yaxis.set_major_locator(MaxNLocator(3 if small else 5, min_n_ticks=2))
    ax.xaxis.set_major_locator(MaxNLocator(4 if small else 8))
    ax.xaxis.set_major_formatter(FuncFormatter(clock))


def fit(ax, series, low, minimum):
    """Set the y range to the data inside the visible window (from 0, with headroom)."""
    peak = 0.0
    for t, values in series:
        if len(t):
            visible = values[t >= low - SAMPLE_SECONDS]
            if visible.size:
                peak = max(peak, float(np.nanmax(visible)))
    ax.set_ylim(0.0, max(minimum, peak * 1.15))


class Slots:
    """Categorical slot per entity: kept while the entity is shown, freed when it leaves."""

    def __init__(self, count):
        self.count = count
        self.slots = {}

    def assign(self, keys):
        keys = list(keys)
        for key in list(self.slots):
            if key not in keys:
                del self.slots[key]
        for key in keys:
            if key not in self.slots:
                used = set(self.slots.values())
                self.slots[key] = next(i for i in range(self.count) if i not in used)
        return self.slots


# ---------------------------------------------------------------------------------------------- plots
class SelectedPlot:
    """CPU % and RAM MB of chosen nodes as stacked axes with a shared x; a third GPU MB axis appears only
    while a shown node uses the GPU, with lines for just those nodes."""

    MEASURES = (('cpu', CPU, 'CPU %', 5.0), ('ram', RAM, 'RAM MB', 10.0), ('gpu', GPU_MB, 'GPU MB', 10.0))

    def __init__(self, figure):
        self.figure = figure
        self.gpu = None
        self.slots = Slots(MAX_SERIES)

    def build(self, gpu):
        self.figure.clear()
        measures = self.MEASURES if gpu else self.MEASURES[:2]
        axes = self.figure.subplots(len(measures), 1, sharex=True)
        self.axes = {}
        for ax, (name, _, ylabel, _) in zip(axes, measures):
            style(ax, ylabel)
            self.axes[name] = ax
        for ax in axes[:-1]:
            ax.tick_params(labelbottom=False)
        axes[-1].set_xlabel('time since GUI start [m:ss]', fontsize=8, color=MUTED)
        self.lines = {name: {} for name in self.axes}
        self.hint = axes[0].text(0.5, 0.5, '', transform=axes[0].transAxes, ha='center', va='center',
                                 fontsize=9, color=MUTED)
        self.title = axes[0].set_title('', fontsize=9, color=INK, loc='left')
        self.legend_keys = None
        self.gpu = gpu

    def update(self, history, keys, length, title=''):
        gpu = any(history.uses_gpu(key) for key in keys)
        if gpu != self.gpu:
            self.build(gpu)
        slots = self.slots.assign(keys)
        low, high = history.window(length)
        for name, column, _, minimum in self.MEASURES:
            if name not in self.axes:
                continue
            ax, lines = self.axes[name], self.lines[name]
            shown = [k for k in keys if history.uses_gpu(k)] if name == 'gpu' else keys
            for key in [k for k in lines if k not in shown]:
                lines.pop(key).remove()
            series = []
            for key in shown:
                data = history.array(key)
                line = lines.get(key)
                if line is None:
                    line, = ax.plot([], [], color=SERIES[slots[key]], linewidth=1.6, label=label(key),
                                    solid_joinstyle='round')
                    lines[key] = line
                line.set_data(data[:, T], data[:, column])
                line.set_linestyle(':' if history.status.get(key) in ('dead', 'gone') else '-')
                series.append((data[:, T], data[:, column]))
            fit(ax, series, low, minimum)
            ax.set_xlim(low, high)
        cpu = self.axes['cpu']
        if tuple(keys) != self.legend_keys:
            self.legend_keys = tuple(keys)
            if cpu.get_legend() is not None:
                cpu.get_legend().remove()
            if keys:
                cpu.legend(handles=[self.lines['cpu'][k] for k in keys], loc='upper left',
                           bbox_to_anchor=(1.01, 1.0), fontsize=7, frameon=False, handlelength=1.6)
        self.hint.set_text('' if keys else 'No samples yet: select one or more rows in the table')
        self.title.set_text(title)


class TotalPlot:
    """Whole stack, each PID once: CPU stacked per process (plus total line), total RAM MB, total GPU MB."""

    def __init__(self, figure, spec):
        self.figure = figure
        axes = [figure.add_subplot(spec[0])]
        axes += [figure.add_subplot(spec[i], sharex=axes[0]) for i in (1, 2)]
        self.cpu, self.ram, self.gpu = axes
        style(self.cpu, 'CPU % per process')
        style(self.ram, 'RAM MB')
        style(self.gpu, 'GPU MB')
        for ax in axes[:2]:
            ax.tick_params(labelbottom=False)
        self.gpu.set_xlabel('time since GUI start [m:ss]', fontsize=8, color=MUTED)
        self.cpu_line, = self.cpu.plot([], [], color=INK, linewidth=1.2, label='total')
        self.ram_line, = self.ram.plot([], [], color=RAM_COLOR, linewidth=1.6)
        self.gpu_line, = self.gpu.plot([], [], color=GPU_COLOR, linewidth=1.6)
        self.title = self.cpu.set_title('', fontsize=9, color=INK, loc='left')
        self.stack = []
        self.slots = Slots(STACK_TOP)

    def update(self, history, length, title=''):
        low, high = history.window(length)
        totals = history.total_array()
        t = totals[:, 0]
        start = int(np.searchsorted(t, low - SAMPLE_SECONDS)) if len(t) else 0
        t = t[start:]
        per_pid = list(history.per_pid)[start:] if start else list(history.per_pid)
        pids = {pid for sample in per_pid for pid in sample}
        cpu = {pid: np.array([sample.get(pid, 0.0) for sample in per_pid]) for pid in pids}
        ranked = sorted(pids, key=lambda pid: -cpu[pid].mean())
        top = sorted(ranked[:STACK_TOP])
        slots = self.slots.assign(top)
        layers = [cpu[pid] for pid in top]
        colors = [SERIES[slots[pid]] for pid in top]
        labels = [history.pid_label(pid) for pid in top]
        if len(ranked) > STACK_TOP:
            layers.append(np.sum([cpu[pid] for pid in ranked[STACK_TOP:]], axis=0))
            colors.append(OTHER)
            labels.append(f'other ({len(ranked) - STACK_TOP} processes)')
        for artist in self.stack:
            artist.remove()
        self.stack = []
        if len(t) and layers:
            self.stack = self.cpu.stackplot(t, layers, colors=colors, labels=labels, edgecolor='white',
                                            linewidth=0.6)
        self.cpu_line.set_data(t, totals[start:, 1])
        self.ram_line.set_data(t, totals[start:, 2])
        self.gpu_line.set_data(t, totals[start:, 3])
        if self.cpu.get_legend() is not None:
            self.cpu.get_legend().remove()
        handles = [self.cpu_line] + list(self.stack)[::-1]  # top of the stack first, like the chart
        self.cpu.legend(handles=handles, loc='upper left', bbox_to_anchor=(1.01, 1.0), fontsize=7,
                        frameon=False, handlelength=1.6)
        fit(self.cpu, [(t, totals[start:, 1])], low, 5.0)
        fit(self.ram, [(t, totals[start:, 2])], low, 10.0)
        fit(self.gpu, [(t, totals[start:, 3])], low, 10.0)
        self.cpu.set_xlim(low, high)
        self.title.set_text(title)


class SmallPlot:
    """One node in the small-multiples grid: CPU % above RAM MB (GPU MB dashed in the MB axes when used)."""

    def __init__(self, figure, spec, key):
        self.key = key
        self.cpu = figure.add_subplot(spec[0])
        self.ram = figure.add_subplot(spec[1], sharex=self.cpu)
        style(self.cpu, 'CPU %', small=True)
        style(self.ram, 'MB', small=True)
        self.cpu.tick_params(labelbottom=False)
        self.cpu_line, = self.cpu.plot([], [], color=CPU_COLOR, linewidth=1.3)
        self.ram_line, = self.ram.plot([], [], color=RAM_COLOR, linewidth=1.3)
        self.gpu_line = None
        self.title = self.cpu.set_title('', fontsize=7, loc='left', pad=3, linespacing=1.3)

    def update(self, history, length):
        data = history.array(self.key)
        low, high = history.window(length)
        self.cpu_line.set_data(data[:, T], data[:, CPU])
        self.ram_line.set_data(data[:, T], data[:, RAM])
        mb = [(data[:, T], data[:, RAM])]
        gpu = history.uses_gpu(self.key)
        if gpu:
            if self.gpu_line is None:
                self.gpu_line, = self.ram.plot([], [], color=GPU_COLOR, linewidth=1.3, linestyle='--')
            self.gpu_line.set_data(data[:, T], data[:, GPU_MB])
            mb.append((data[:, T], data[:, GPU_MB]))
        fit(self.cpu, [(data[:, T], data[:, CPU])], low, 5.0)
        fit(self.ram, mb, low, 10.0)
        self.cpu.set_xlim(low, high)
        status = history.status.get(self.key, '')
        latest = data[-1] if data.size else None
        text = f'{short(self.key[0])} ({self.key[1]})' + (f'  [{status}]' if status in ('dead', 'gone', 'stale') else '')
        if latest is not None:
            text += f'\n{latest[CPU]:.1f} %   {latest[RAM]:.0f} MB' + (f'   GPU {latest[GPU_MB]:.0f} MB, dashed' if gpu else '')
        self.title.set_text(text)
        self.title.set_color(DEAD if status in ('dead', 'gone') else INK)


def draw_export(figure, history, length, keys, title, columns=3):
    """Everything on one figure: the total graph on top, a small multiple per node below."""
    rows = max(1, -(-len(keys) // columns))
    outer = figure.add_gridspec(2, 1, height_ratios=[6.0, 2.1 * rows])
    total = TotalPlot(figure, outer[0].subgridspec(3, 1, height_ratios=[2, 1, 1]))
    total.update(history, length, title)
    grid = outer[1].subgridspec(rows, columns)
    for i, key in enumerate(keys):
        plot = SmallPlot(figure, grid[i // columns, i % columns].subgridspec(2, 1), key)
        plot.update(history, length)
