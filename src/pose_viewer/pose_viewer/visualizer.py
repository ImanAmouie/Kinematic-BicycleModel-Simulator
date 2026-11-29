"""Matplotlib view that draws a vehicle pose (x, y, theta) and its trail."""

from collections import deque
import math
import threading
import time

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.colors import to_rgb
from matplotlib.patches import Circle


def _contrasting_color(background_color: str) -> str:
    """Return black or white, whichever is readable on the given background."""
    red, green, blue = to_rgb(background_color)
    luminance = 0.2126 * red + 0.7152 * green + 0.0722 * blue
    return "black" if luminance > 0.5 else "white"


class PoseVisualizer:
    """Draw the latest pose as a point plus heading arrow, with a path trail.

    ``update_pose`` may be called from any thread. ``run`` must be called from
    the main thread because GUI event loops generally require it.
    """

    STALE_AFTER_S = 1.0

    def __init__(
        self,
        background_color: str,
        point_radius: float,
        point_color: str,
        heading_length: float,
        x_axis_scale: float,
        y_axis_scale: float,
        trail_color: str,
        trail_line_width: float,
        max_points: int,
    ):
        self._lock = threading.Lock()
        self._pose = None            # (x, y, theta) of the latest message
        self._last_update = None     # time.monotonic() of the latest message
        self._trail_x = deque(maxlen=max_points)
        self._trail_y = deque(maxlen=max_points)
        self._heading_length = heading_length
        self._animation = None

        foreground = _contrasting_color(background_color)

        self.fig, self.ax = plt.subplots(figsize=(7, 7))
        self.fig.canvas.manager.set_window_title("Pose viewer")
        self.fig.patch.set_facecolor(background_color)
        self.ax.set_facecolor(background_color)
        self.ax.set_xlim(-x_axis_scale, x_axis_scale)
        self.ax.set_ylim(-y_axis_scale, y_axis_scale)
        self.ax.set_aspect("equal", adjustable="box")
        self.ax.set_xlabel("x [m]", color=foreground)
        self.ax.set_ylabel("y [m]", color=foreground)
        self.ax.tick_params(colors=foreground)
        for spine in self.ax.spines.values():
            spine.set_color(foreground)
        self.ax.grid(True, alpha=0.3, color=foreground)

        (self._trail_line,) = self.ax.plot(
            [], [], color=trail_color, linewidth=trail_line_width, zorder=2
        )
        self._point = Circle(
            (0.0, 0.0), point_radius, color=point_color, zorder=3, visible=False
        )
        self.ax.add_patch(self._point)
        # Heading arrow: tail at the vehicle position, tip along theta.
        self._arrow = self.ax.annotate(
            "",
            xy=(1.0, 0.0),
            xytext=(0.0, 0.0),
            arrowprops=dict(arrowstyle="-|>", color=point_color, linewidth=1.5),
            zorder=4,
            visible=False,
        )
        self._text = self.ax.text(
            0.02, 0.98, "Waiting for pose messages ...",
            transform=self.ax.transAxes, va="top", ha="left",
            family="monospace", fontsize=9, color=foreground,
        )
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    # ------------------------------------------------------------------ input
    def update_pose(self, x: float, y: float, theta: float) -> None:
        """Store the newest pose and extend the trail (thread-safe)."""
        with self._lock:
            self._pose = (x, y, theta)
            self._last_update = time.monotonic()
            if not self._trail_x or (x, y) != (self._trail_x[-1], self._trail_y[-1]):
                self._trail_x.append(x)
                self._trail_y.append(y)

    def clear_trail(self) -> None:
        """Forget the drawn path, keeping only the current position."""
        with self._lock:
            self._trail_x.clear()
            self._trail_y.clear()
            if self._pose is not None:
                self._trail_x.append(self._pose[0])
                self._trail_y.append(self._pose[1])

    def _on_key(self, event) -> None:
        if event.key == "c":
            self.clear_trail()

    # ---------------------------------------------------------------- drawing
    def _redraw(self, _frame) -> None:
        with self._lock:
            pose = self._pose
            last_update = self._last_update
            xs = list(self._trail_x)
            ys = list(self._trail_y)
        if pose is None:
            return

        x, y, theta = pose
        self._trail_line.set_data(xs, ys)

        self._point.center = (x, y)
        self._point.set_visible(True)

        self._arrow.xyann = (x, y)
        self._arrow.xy = (
            x + self._heading_length * math.cos(theta),
            y + self._heading_length * math.sin(theta),
        )
        self._arrow.set_visible(True)

        notes = []
        x_min, x_max = self.ax.get_xlim()
        y_min, y_max = self.ax.get_ylim()
        if not (x_min <= x <= x_max and y_min <= y <= y_max):
            notes.append("outside view")
        age = time.monotonic() - last_update
        if age > self.STALE_AFTER_S:
            notes.append(f"no update for {age:.1f} s")
        note_text = f"\n({', '.join(notes)})" if notes else ""

        self._text.set_text(
            f"x     = {x: .3f} m\n"
            f"y     = {y: .3f} m\n"
            f"theta = {theta: .3f} rad ({math.degrees(theta): .1f} deg)"
            f"{note_text}"
        )

    def run(self, interval_ms: float) -> None:
        """Open the window and block until it is closed (main thread only)."""
        self._animation = FuncAnimation(
            self.fig, self._redraw, interval=interval_ms, cache_frame_data=False
        )
        plt.show()
