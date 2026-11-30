"""'Nodes' tab: CPU / RAM / GPU and liveness of every stack node, from the ros2top registry + the ROS graph.

ros2top is a pip package (pip install ros2top), not a rosdep key. Without it the tab only shows a hint.
All sampling runs on a QTimer in the Qt thread; the ROS thread is only asked for the graph node names.
"""

import csv
import json
import os
import time

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from PyQt5.QtCore import QItemSelection, QItemSelectionModel, QPoint, QRect, QTimer, Qt
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QAbstractItemView, QComboBox, QGridLayout, QHBoxLayout, QHeaderView, QLabel, QMessageBox, QPushButton,
    QScrollArea, QSizePolicy, QSplitter, QStackedWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from . import node_graphs

try:
    import psutil
    import ros2top
    from ros2top import NodeMonitor
    IMPORT_ERROR = None
except ImportError as error:  # the rest of the GUI keeps working without it
    ros2top = None
    IMPORT_ERROR = str(error)

REFRESH_MS = 2000
HEARTBEAT_MS = 3000
STALE_SECONDS = 10.0
# Graph-internal nodes (ros2 CLI daemon, ros2top's own discovery, tf2 listener helpers) and the GUI's
# transient helper nodes.
HIDDEN_PREFIXES = ('_', 'ros2top_', 'transform_listener_impl_', 'p7_gui_')
COLUMNS = ('Node', 'PID', 'Status', 'CPU%', 'RAM MB', 'GPU MB', 'GPU%', 'Uptime', 'HB')
COLUMN_TIPS = {'CPU%': 'CPU of the whole process, % of all cores', 'GPU%': 'GPU utilisation',
               'HB': 'Age of the last ros2top heartbeat (— for launch-registered nodes)'}
STATUS_COLORS = {'OK': '#2ca02c', 'stale': '#e6b800', 'unregistered': '#9e9e9e', 'dead': '#d62728'}
NONE = '—'
EXPORT_DIR = 'p7_gui_exports'
DEFAULT_SELECTION = 5  # nodes shown in the 'Selected nodes' view while no row is selected
GRID_COLUMNS = 3
SMALL_HEIGHT = 185  # px per small multiple


def hidden(name):
    return name.rsplit('/', 1)[-1].startswith(HIDDEN_PREFIXES)


def format_age(seconds):
    if seconds is None:
        return NONE
    seconds = max(0, int(seconds))
    hours, rest = divmod(seconds, 3600)
    return f'{hours}:{rest // 60:02d}:{rest % 60:02d}' if hours else f'{rest // 60}:{rest % 60:02d}'


class SortItem(QTableWidgetItem):
    """Table cell that shows `text` but sorts by `key` (numbers sort numerically, '—' last)."""

    def __init__(self, text, key=None):
        super().__init__(text)
        self.key = key

    def __lt__(self, other):
        if isinstance(other, SortItem) and self.key is not None and other.key is not None:
            return self.key < other.key
        return self.text() < other.text()


class NodesWidget(QWidget):
    def __init__(self, node, log, default_name):
        super().__init__()
        self.node = node
        self.log = log  # MainWindow.append_log
        self.default_name = default_name  # MainWindow.default_name, for the shared export naming
        self.rows = []
        self.sized = False  # columns sized to the first fill, then left to the user
        layout = QVBoxLayout(self)
        self.summary_label = QLabel()
        self.totals_label = QLabel()
        if ros2top is None:
            self.summary_label.setText(f'ros2top is not available ({IMPORT_ERROR}).\n'
                                       'Install it with "pip install ros2top" to monitor the stack nodes.')
            layout.addWidget(self.summary_label)
            layout.addStretch(1)
            return

        self.history = node_graphs.History()
        self.selected = []  # (name, pid) keys of the selected table rows, in selection order
        self.refilling = False
        self.small = {}  # (name, pid) -> (canvas, SmallPlot) of the small-multiples grid
        self.dirty = set()  # small multiples with new data that were not visible at the last redraw
        top = QWidget()
        top_layout = QVBoxLayout(top)
        top_layout.setContentsMargins(0, 0, 0, 0)
        row = QHBoxLayout()
        self.summary_label.setWordWrap(True)
        row.addWidget(self.summary_label, 1)
        export = QPushButton('Export CSV')
        export.clicked.connect(self.export_csv)
        row.addWidget(export)
        top_layout.addLayout(row)
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        for column, title in enumerate(COLUMNS):
            if title in COLUMN_TIPS:
                self.table.horizontalHeaderItem(column).setToolTip(COLUMN_TIPS[title])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.verticalHeader().setVisible(False)
        header = self.table.horizontalHeader()
        # Node always shows the full name; the other columns are sized to their content once filled
        # and the last one takes any spare width. Short headers keep all columns visible at the
        # default window width.
        header.setStretchLastSection(True)
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.table.setTextElideMode(Qt.ElideMiddle)
        self.table.setSortingEnabled(True)
        self.table.sortByColumn(0, Qt.AscendingOrder)
        self.table.itemSelectionChanged.connect(self.on_selection_changed)
        top_layout.addWidget(self.table)
        font = self.totals_label.font()
        font.setBold(True)
        self.totals_label.setFont(font)
        top_layout.addWidget(self.totals_label)
        splitter = QSplitter(Qt.Vertical)
        splitter.addWidget(top)
        splitter.addWidget(self._build_graphs())
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([1000, 1000])  # half table, half graphs (the canvases would otherwise win)
        splitter.setChildrenCollapsible(False)
        layout.addWidget(splitter)

        # Registry only: auto_discovery would spin its own rclpy node, which does not see the Zenoh graph.
        self.monitor = NodeMonitor(refresh_interval=0.0, auto_discovery=False)
        self.registry_file = os.path.join(ros2top.get_registry_location(), 'nodes.json')
        # The GUI registers itself under its ROS name and keeps a heartbeat going.
        self.own_name = node.get_fully_qualified_name()
        ros2top.register_node(self.own_name, {'description': 'P7 operator GUI', 'node_type': 'gui'})
        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.timeout.connect(lambda: ros2top.heartbeat(self.own_name))
        self.heartbeat_timer.start(HEARTBEAT_MS)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(REFRESH_MS)
        self.refresh()

    def _build_graphs(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        bar = QHBoxLayout()
        bar.addWidget(QLabel('Graphs'))
        self.view_box = QComboBox()
        self.view_box.addItem('Selected nodes')
        self.view_box.addItem('All nodes (grid)')
        self.view_box.addItem('Total (each PID once)')
        self.view_box.setToolTip('Selected nodes: the rows selected in the table (Ctrl/Shift for several), '
                                 'or the busiest nodes while nothing is selected.')
        bar.addWidget(self.view_box)
        self.window_box = QComboBox()
        for text, seconds in node_graphs.WINDOWS:
            self.window_box.addItem(text, seconds)
        self.window_box.setCurrentIndex(node_graphs.DEFAULT_WINDOW)
        bar.addWidget(self.window_box)
        bar.addStretch(1)
        for text, slot in (('Save graphs PNG', self.export_graphs_png), ('Export history CSV', self.export_history_csv),
                           ('Clear history', self.clear_history)):
            button = QPushButton(text)
            button.clicked.connect(lambda _=False, slot=slot: slot())
            bar.addWidget(button)
        layout.addLayout(bar)

        self.graph_stack = QStackedWidget()
        self.selected_figure = Figure(figsize=(8, 4), layout='constrained')
        self.selected_canvas = FigureCanvasQTAgg(self.selected_figure)
        self.selected_plot = node_graphs.SelectedPlot(self.selected_figure)
        self.graph_stack.addWidget(self.selected_canvas)

        self.grid_area = QScrollArea()
        self.grid_area.setWidgetResizable(True)
        self.grid_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.grid_widget = QWidget()
        self.grid_layout = QGridLayout(self.grid_widget)
        self.grid_layout.setContentsMargins(0, 0, 0, 0)
        self.grid_layout.setSpacing(2)
        self.grid_area.setWidget(self.grid_widget)
        self.grid_area.verticalScrollBar().valueChanged.connect(lambda _: self.draw_visible_small())
        self.graph_stack.addWidget(self.grid_area)

        self.total_figure = Figure(figsize=(8, 4), layout='constrained')
        self.total_canvas = FigureCanvasQTAgg(self.total_figure)
        self.total_plot = node_graphs.TotalPlot(
            self.total_figure, self.total_figure.add_gridspec(3, 1, height_ratios=[2, 1, 1]))
        self.graph_stack.addWidget(self.total_canvas)
        layout.addWidget(self.graph_stack, 1)
        self.view_box.currentIndexChanged.connect(self.on_view_changed)
        self.window_box.currentIndexChanged.connect(lambda _: self.redraw_graphs())
        return panel

    def shutdown(self):
        if ros2top is not None:
            self.timer.stop()
            self.heartbeat_timer.stop()
            ros2top.unregister_node(self.own_name)

    # ------------------------------------------------------------------ data
    def read_registry(self):
        try:
            with open(self.registry_file) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def collect(self):
        """Rows (dicts) for the table plus the per-PID totals and node counts."""
        now = time.time()
        self.monitor.update_nodes()
        infos = self.monitor.get_node_info_list()  # live registered PIDs only
        cpu, ram, gpu = self.monitor.get_process_totals(infos)
        metrics = {(info.name, info.pid): info for info in infos}
        graph = {name for name in self.node.graph_node_names() if not hidden(name)}

        rows, registered = [], set()
        for key, data in self.read_registry().items():
            name = data.get('node_name', key)
            prefix = key.split(':', 1)[0]
            pid = data.get('pid', int(prefix) if prefix.isdigit() else None)  # keys are "pid:/name"
            if hidden(name) or pid is None:
                continue
            alive = psutil.pid_exists(pid)
            launch = (data.get('additional_info') or {}).get('registered_by') == 'launch'
            heartbeat = None if launch else now - data.get('last_seen', now)
            if not alive:
                status = 'dead'
            elif launch or heartbeat < STALE_SECONDS:
                status = 'OK'
            else:
                status = 'stale'
            if alive:
                registered.add(name)
            info = metrics.get((name, pid)) if alive else None
            rows.append({
                'node': name, 'pid': pid, 'status': status,
                'cpu': info.cpu_percent if info else None, 'ram': info.ram_mb if info else None,
                'gpu_mb': info.gpu_memory_mb if info else None, 'gpu_pct': info.gpu_utilization if info else None,
                'uptime': now - info.start_time if info else None, 'heartbeat': heartbeat,
            })
        for name in sorted(graph - registered):  # on the graph but never registered with ros2top
            rows.append({'node': name, 'pid': None, 'status': 'unregistered', 'cpu': None, 'ram': None,
                         'gpu_mb': None, 'gpu_pct': None, 'uptime': None, 'heartbeat': None})
        return rows, (cpu, ram, gpu), (len(registered), len(graph))

    # ------------------------------------------------------------------ view
    def refresh(self):
        rows, (cpu, ram, gpu), (n_registered, n_graph) = self.collect()
        self.rows = rows
        self.history.record(rows, (cpu, ram, gpu))
        n_dead = sum(r['status'] == 'dead' for r in rows)
        n_stale = sum(r['status'] == 'stale' for r in rows)
        self.summary_label.setText(
            f'{n_registered} registered / {n_graph} on graph'
            + (f'  |  {n_stale} stale' if n_stale else '') + (f'  |  {n_dead} dead' if n_dead else ''))
        self.summary_label.setToolTip(f'ros2top registry: {self.registry_file}')
        self.totals_label.setText(f'Total (each PID counted once): CPU {cpu:.1f} %   RAM {ram:.0f} MB   '
                                  f'GPU {gpu} MB')

        def number(value, fmt):
            return SortItem(NONE, -1.0) if value is None else SortItem(format(value, fmt), float(value))

        self.refilling = True  # the refill must not change self.selected
        self.table.setSortingEnabled(False)  # refill without re-sorting on every cell
        self.table.setRowCount(len(rows))
        for i, r in enumerate(rows):
            status = SortItem(r['status'])
            status.setBackground(QColor(STATUS_COLORS[r['status']]))
            status.setForeground(QColor('white' if r['status'] in ('OK', 'dead') else 'black'))
            status.setTextAlignment(Qt.AlignCenter)
            name = SortItem(r['node'])
            name.setData(Qt.UserRole, (r['node'], r['pid']))
            cells = [name, number(r['pid'], 'd'), status, number(r['cpu'], '.1f'),
                     number(r['ram'], '.0f'), number(r['gpu_mb'], 'd'), number(r['gpu_pct'], '.0f'),
                     SortItem(format_age(r['uptime']), r['uptime'] if r['uptime'] is not None else -1.0),
                     SortItem(format_age(r['heartbeat']), r['heartbeat'] if r['heartbeat'] is not None else -1.0)]
            for column, cell in enumerate(cells):
                if column != 0 and column != 2:
                    cell.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.table.setItem(i, column, cell)
        self.table.setSortingEnabled(True)
        self.restore_selection()
        self.refilling = False
        self.redraw_graphs()
        header = self.table.horizontalHeader()
        if not self.sized and rows:  # header hints reserve room for sort arrows; size to the text instead
            self.sized = True
            metrics = header.fontMetrics()
            for column, title in enumerate(COLUMNS):
                if column == 0:
                    continue
                title = 'unregistered' if title == 'Status' else title  # widest status
                header.resizeSection(column, max(self.table.sizeHintForColumn(column),
                                                 metrics.horizontalAdvance(title) + 10))

    # ------------------------------------------------------------------ selection
    def row_key(self, row):
        item = self.table.item(row, 0)
        return None if item is None else item.data(Qt.UserRole)

    def on_selection_changed(self):
        if self.refilling:
            return
        rows = sorted({index.row() for index in self.table.selectionModel().selectedRows()})
        keys = [self.row_key(row) for row in rows]
        keys = [key for key in keys if key is not None and key[1] is not None]
        # Keep the order in which nodes were picked, so their colours stay put.
        self.selected = [key for key in self.selected if key in keys] + [k for k in keys if k not in self.selected]
        if self.graph_stack.currentIndex() == 0:
            self.redraw_graphs()

    def restore_selection(self):
        """Re-select the rows of self.selected after a refill/re-sort (rows move, keys do not)."""
        wanted = set(self.selected)
        model = self.table.selectionModel()
        selection = QItemSelection()
        last = self.table.columnCount() - 1
        for row in range(self.table.rowCount()):
            if self.row_key(row) in wanted:
                selection.select(model.model().index(row, 0), model.model().index(row, last))
        model.select(selection, QItemSelectionModel.ClearAndSelect)

    def graph_keys(self):
        """Nodes of the 'Selected nodes' view and its title."""
        keys = [key for key in self.selected if key in self.history.nodes][:node_graphs.MAX_SERIES]
        if keys:
            extra = len(self.selected) - len(keys)
            return keys, f'{len(keys)} selected node(s)' + (f', first {len(keys)} shown' if extra > 0 else '')
        live = [key for key in self.history.keys() if self.history.status.get(key) not in ('dead', 'gone')]
        live.sort(key=lambda key: -self.history.latest_cpu(key))
        return (sorted(live[:DEFAULT_SELECTION]),
                f'Busiest {min(DEFAULT_SELECTION, len(live))} nodes by CPU (select rows in the table to choose)')

    # ------------------------------------------------------------------ graphs
    def on_view_changed(self, index):
        self.graph_stack.setCurrentIndex(index)
        self.redraw_graphs()

    def showEvent(self, event):
        super().showEvent(event)
        if ros2top is not None:
            self.redraw_graphs()

    def redraw_graphs(self):
        """Update only the visible view; draw_idle coalesces into one paint."""
        if not self.isVisible():
            self.dirty.update(self.history.nodes)
            return
        length = self.window_box.currentData()
        view = self.graph_stack.currentIndex()
        if view == 0:
            keys, title = self.graph_keys()
            self.selected_plot.update(self.history, keys, length, title)
            self.selected_canvas.draw_idle()
        elif view == 1:
            self.sync_small()
            self.dirty.update(self.small)
            self.draw_visible_small()
        else:
            self.total_plot.update(self.history, length, 'Total of all registered processes, each PID once')
            self.total_canvas.draw_idle()
        if view != 1:  # the grid catches up when it is shown
            self.dirty.update(self.history.nodes)

    def sync_small(self):
        """One canvas per (node, pid) in the history, sorted by name; the grid is rebuilt only on changes."""
        keys = self.history.keys()
        if keys == sorted(self.small):
            return
        for key in [k for k in self.small if k not in self.history.nodes]:
            canvas, _ = self.small.pop(key)
            canvas.setParent(None)
            canvas.deleteLater()
        for key in keys:
            if key not in self.small:
                figure = Figure(figsize=(3, 1.8))
                canvas = FigureCanvasQTAgg(figure)
                canvas.setFixedHeight(SMALL_HEIGHT)
                canvas.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
                spec = figure.add_gridspec(2, 1, left=0.17, right=0.97, top=0.79, bottom=0.13, hspace=0.12)
                self.small[key] = (canvas, node_graphs.SmallPlot(figure, spec, key))
        for key in keys:
            self.grid_layout.removeWidget(self.small[key][0])
        for i, key in enumerate(keys):
            self.grid_layout.addWidget(self.small[key][0], i // GRID_COLUMNS, i % GRID_COLUMNS)
        self.grid_layout.setRowStretch(-(-len(keys) // GRID_COLUMNS), 1)
        self.dirty.update(keys)

    def draw_visible_small(self):
        if self.graph_stack.currentIndex() != 1 or not self.isVisible():
            return
        viewport = QRect(QPoint(0, self.grid_area.verticalScrollBar().value()), self.grid_area.viewport().size())
        length = self.window_box.currentData()
        for key in list(self.dirty):
            if key not in self.small:
                self.dirty.discard(key)
                continue
            canvas, plot = self.small[key]
            if canvas.geometry().intersects(viewport):
                plot.update(self.history, length)
                canvas.draw_idle()
                self.dirty.discard(key)

    def clear_history(self):
        answer = QMessageBox.question(self, 'Clear history',
                                      'Delete the recorded CPU / RAM / GPU history of all nodes (dead ones too)?')
        if answer != QMessageBox.Yes:
            return
        self.history.clear()
        self.dirty.clear()
        self.sync_small()
        self.redraw_graphs()
        self.log('Node resource history cleared')

    # ------------------------------------------------------------------ export
    def export_path(self, prefix, extension):
        directory = os.path.join(os.getcwd(), EXPORT_DIR)  # same folder and stamp as the other exports
        os.makedirs(directory, exist_ok=True)
        return os.path.join(directory, self.default_name(extension).replace('p7_flight_', prefix))

    def export_graphs_png(self, path=None):
        if ros2top is None:
            return
        path = path or self.export_path('p7_nodes_graphs_', 'png')
        keys = self.history.keys()
        rows = max(1, -(-len(keys) // GRID_COLUMNS))
        figure = Figure(figsize=(14, 6.0 + 2.1 * rows), layout='constrained')
        FigureCanvasAgg(figure)
        length = self.window_box.currentData()
        title = (f'{time.strftime("%Y-%m-%d %H:%M")} | node resources, {self.window_box.currentText().lower()} | '
                 f'total of all registered processes, each PID once')
        node_graphs.draw_export(figure, self.history, length, keys, title, GRID_COLUMNS)
        figure.savefig(path, dpi=120)
        self.log(f'Node graphs exported to {path}')

    def export_history_csv(self, path=None):
        if ros2top is None:
            return
        path = path or self.export_path('p7_nodes_history_', 'csv')
        with open(path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(('t', 'node', 'pid', 'cpu', 'ram', 'gpu_mb', 'gpu_pct'))
            for t, name, pid, cpu, ram, gpu_mb, gpu_pct in self.history.rows_long():
                writer.writerow((f'{t:.2f}', name, pid, f'{cpu:.2f}', f'{ram:.2f}', f'{gpu_mb:.0f}', f'{gpu_pct:.1f}'))
        self.log(f'Node resource history exported to {path} (t = seconds since GUI start)')

    def auto_export(self, stem):
        """Called by MainWindow.auto_export with its p7_flight_<stamp> stem."""
        if ros2top is None:
            return
        self.export_graphs_png(stem.replace('p7_flight_', 'p7_nodes_graphs_') + '.png')
        self.export_history_csv(stem.replace('p7_flight_', 'p7_nodes_history_') + '.csv')

    def export_csv(self):
        path = self.export_path('p7_nodes_', 'csv')
        keys = ('node', 'pid', 'status', 'cpu', 'ram', 'gpu_mb', 'gpu_pct', 'uptime', 'heartbeat')
        with open(path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(('node', 'pid', 'status', 'cpu_percent', 'ram_mb', 'gpu_mb', 'gpu_percent',
                             'uptime_s', 'heartbeat_age_s'))
            for r in self.rows:
                writer.writerow(['' if r[k] is None else (f'{r[k]:.2f}' if isinstance(r[k], float) else r[k])
                                 for k in keys])
        self.log(f'Node table exported to {path}')
