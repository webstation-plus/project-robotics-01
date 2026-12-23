"""Interactive timer-driven view of the live mission state."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import PillowWriter
from matplotlib.colors import ListedColormap
from matplotlib.widgets import Button, Slider

from .map import GridMap, GridPosition


class MotionView:
    def __init__(
        self,
        grid_map: GridMap,
        start: GridPosition,
        goal: GridPosition,
        *,
        interactive: bool = False,
    ):
        self.figure, self.ax = plt.subplots(figsize=(8, 6))
        self.figure.subplots_adjust(bottom=0.35 if interactive else 0.20, top=0.85)
        h, w = grid_map.shape
        self.ax.imshow(
            grid_map.to_numpy(),
            cmap=ListedColormap(["white", "#77838D"]),
            vmin=0,
            vmax=1,
            interpolation="nearest",
            origin="upper",
        )
        self.ax.set_xticks(np.arange(-0.5, w, 1), minor=True)
        self.ax.set_yticks(np.arange(-0.5, h, 1), minor=True)
        self.ax.grid(which="minor", linewidth=0.4, color="#BCC8D2")
        self.ax.set(xlabel="Column", ylabel="Row", aspect="equal")
        for pos, label in (
            ((start, "S/G"),) if start == goal else ((start, "S"), (goal, "G"))
        ):
            self.ax.annotate(
                label,
                (pos[1], pos[0]),
                xytext=(0, 10),
                textcoords="offset points",
                ha="center",
            )
        (self.outbound,) = self.ax.plot(
            [], [], "--", color="#247F85", label="Outbound plan"
        )
        (self.returning,) = self.ax.plot(
            [], [], "--", color="#D97706", label="Return plan"
        )
        (self.trail,) = self.ax.plot(
            [], [], "-", color="#247F85", lw=2.5, label="Outbound moved"
        )
        (self.back_trail,) = self.ax.plot(
            [], [], "-", color="#D97706", lw=2.5, label="Return moved"
        )
        (self.robot,) = self.ax.plot(
            [],
            [],
            "o",
            color="#183B56",
            markersize=10,
            markeredgecolor="white",
            label="Robot",
        )
        self.ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=3)

    def render(self, s, running=False):
        for artist, path in (
            (self.outbound, s.outbound_path),
            (self.returning, s.return_path),
            (self.trail, s.history[: s.outbound_moves + 1]),
            (self.back_trail, s.history[s.outbound_moves :] if s.return_moves else ()),
            (self.robot, (s.position,)),
        ):
            artist.set_data([p[1] for p in path or ()], [p[0] for p in path or ()])
        status = s.status.value if s.status else s.phase.value
        status = status.replace("_", " ").title()
        mode = "Finished" if s.status else "Running" if running else "Paused"
        self.ax.set_title(
            f"{status} | {mode}\n"
            f"Outbound: {s.outbound_moves} | "
            f"Return: {s.return_moves} | Total: {s.moves}"
        )


class MotionAnimation(MotionView):
    def __init__(self, grid_map, start, goal, simulator, *, interval=300):
        if interval <= 0:
            raise ValueError("interval must be positive")
        super().__init__(grid_map, start, goal, interactive=True)
        self.simulator = simulator
        self.running = False
        self.timer = self.figure.canvas.new_timer(interval=interval)
        self.timer.add_callback(self._tick)
        self.buttons = []
        for i, (label, callback) in enumerate(
            (
                ("Run", self.resume),
                ("Pause", self.pause),
                ("Step", self.step),
                ("Reset", self.reset),
            )
        ):
            button = Button(
                self.figure.add_axes([0.1 + i * 0.2, 0.04, 0.17, 0.06]), label
            )
            button.on_clicked(callback)
            self.buttons.append(button)
        self.figure.canvas.mpl_connect("close_event", self._close)
        self.speed = Slider(
            self.figure.add_axes([0.23, 0.13, 0.55, 0.03]),
            "ms",
            1,
            max(1000, interval),
            valinit=interval,
            valstep=1,
        )
        self.speed.on_changed(self.set_interval)
        self.figure.canvas.mpl_connect("key_press_event", self._key)
        self.render()

    def render(self):
        super().render(self.simulator.snapshot, self.running)
        self.figure.canvas.draw_idle()

    def _close(self, event=None):
        self.running = False
        self.timer.stop()

    def set_interval(self, interval):
        self.timer.interval = max(1, int(interval))

    def _advance(self):
        try:
            self.simulator.step()
        except Exception:
            self.pause()
            raise
        if self.simulator.is_finished:
            self.pause()
        self.render()

    def _tick(self):
        if self.running:
            self._advance()

    def resume(self, event=None):
        if not self.simulator.is_finished and not self.running:
            self.running = True
            self.timer.start()
            self.render()

    def pause(self, event=None):
        self.running = False
        self.timer.stop()
        self.render()

    def step(self, event=None):
        self.pause()
        self._advance()

    def reset(self, event=None):
        self.pause()
        self.simulator.reset()
        self.render()

    def _key(self, event):
        if event.key == " ":
            self.pause() if self.running else self.resume()
        elif event.key == "right":
            self.step()
        elif event.key == "r":
            self.reset()


def save_motion_gif(grid_map, start, goal, simulator, path, *, interval=300):
    """Export a fresh mission without GUI controls; return result and grabs."""
    if interval <= 0:
        raise ValueError("interval must be positive")
    simulator.reset()
    view = MotionView(grid_map, start, goal)
    writer = PillowWriter(fps=1000 / interval)
    grabs = 0
    hold = max(1, round(1000 / interval))
    try:
        with writer.saving(view.figure, path, dpi=80):
            view.render(simulator.snapshot)
            for _ in range(hold):
                writer.grab_frame()
                grabs += 1
            while not simulator.is_finished:
                view.render(simulator.step(), running=True)
                for _ in range(hold if simulator.is_finished else 1):
                    writer.grab_frame()
                    grabs += 1
        return simulator.result(), grabs
    finally:
        plt.close(view.figure)
