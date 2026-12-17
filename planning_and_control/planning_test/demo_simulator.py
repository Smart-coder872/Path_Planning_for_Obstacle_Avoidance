import random
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from fakehelper import calc_distance
from fakerrt import RRT
from fakedstar import DStarLite


INF = float("inf")


class Environment:
    """Shared world: obstacles, start, goal. No algorithm logic."""
    def __init__(self, side_len=100, cell_margin=0.7):
        self.side_len = side_len
        self.cell_margin = cell_margin
        self.num_obs = random.randint(15, 25)
        self.obstacle_props = self.gen_obstacles(self.num_obs)
        self.start, self.end = self.gen_start_end()
        self.blocked = self.circles_to_cells()

    def gen_obstacles(self, num):
        obstacles = []
        while len(obstacles) < num:
            center = (self.side_len * random.random(), self.side_len * random.random())
            radius = 10 * random.random()
            if all(calc_distance(center, c) >= radius + r for c, r in obstacles):
                obstacles.append([center, radius])
        return obstacles

    def obstacle_check(self, point):
        return any(calc_distance(point, c) <= r for c, r in self.obstacle_props)

    def gen_start_end(self):
        while True:
            start = (10 + 20 * random.random(), 10 + 20 * random.random())
            if not self.obstacle_check(start):
                break
        while True:
            end = (70 + 20 * random.random(), 70 + 20 * random.random())
            if not self.obstacle_check(end):
                break
        return start, end

    def circles_to_cells(self):
        m = self.cell_margin
        return {(x, y) for x in range(self.side_len) for y in range(self.side_len)
                if any(calc_distance((x, y), c) <= r + m for c, r in self.obstacle_props)}

    def cell(self, p):
        clamp = lambda v: min(self.side_len - 1, max(0, round(v)))
        return (clamp(p[0]), clamp(p[1]))


class PlanningSimulator:
    def __init__(self, env, live=True, pause_s=0.1, draw_every=20):
        self.env = env
        self.live = live
        self.pause_s = pause_s
        self.draw_every = draw_every

        self.rrt_alg = RRT(
            side_len=env.side_len,
            num_obs=env.num_obs,
            obstacle_props=env.obstacle_props,
            start=env.start,
            end=env.end,
            nodes_list=[["q0", env.start, None]],
        )
        self.rrt_path = []

        # D* Lite works purely on the grid, start to goal
        self.ds_start = env.cell(env.start)
        self.ds_goal = env.cell(env.end)
        self.dstarlite_alg = None
        self.trail = []

        self._init_plot()

    # ---------- plotting ----------
    def _draw_world(self, ax, title):
        env = self.env
        for (cx, cy), r in env.obstacle_props:
            ax.add_patch(plt.Circle((cx, cy), r, color="gray", alpha=0.5, zorder=1))
        ax.plot(*env.start, "go", ms=10, zorder=6, label="Start")
        ax.plot(*env.end, "r*", ms=15, zorder=6, label="Goal")
        ax.set_xlim(0, env.side_len)
        ax.set_ylim(0, env.side_len)
        ax.set_aspect("equal")
        ax.set_title(title)

    def _init_plot(self):
        if self.live:
            plt.ion()
        self.fig, (self.ax_rrt, self.ax_ds) = plt.subplots(1, 2, figsize=(14, 7))

        self._draw_world(self.ax_rrt, "RRT")
        self.tree_lc = LineCollection([], colors="lightblue", linewidths=0.6, zorder=2)
        self.ax_rrt.add_collection(self.tree_lc)
        (self.rrt_line,) = self.ax_rrt.plot([], [], color="blue", lw=1.5, zorder=3,
                                            label="RRT path")
        self.ax_rrt.legend(loc="upper left", fontsize=8)

        self._draw_world(self.ax_ds, "D* Lite")
        self.disc_scatter = self.ax_ds.scatter([], [], color="black", s=6, alpha=0.5,
                                               zorder=4, label="Discovered obstacle cells")
        (self.trail_line,) = self.ax_ds.plot([], [], color="red", lw=2, zorder=5,
                                             label="D* Lite path")
        (self.robot_dot,) = self.ax_ds.plot([], [], "mo", ms=8, zorder=7, label="Robot")
        self.ax_ds.legend(loc="upper left", fontsize=8)

    def _pause(self):
        if self.live:
            plt.pause(self.pause_s)

    # ---------- callbacks ----------
    def _on_tree_node(self, rrt):
        if len(rrt.nodes_list) % self.draw_every == 0:
            self.tree_lc.set_segments(rrt.segments_list)
            self.ax_rrt.set_title("RRT: {} nodes".format(len(rrt.nodes_list)))
            self._pause()

    def _on_dstar_step(self, ds):
        self.trail_line.set_data(*zip(*ds.path))
        self.robot_dot.set_data([ds.s_start[0]], [ds.s_start[1]])
        known = {v for (_, v), c in ds.edge_costs.items() if c == INF and v in ds.obstacles}
        if known:
            self.disc_scatter.set_offsets(list(known))
        if len(ds.path) % self.draw_every == 0:
            self.ax_ds.set_title("D* Lite: robot at {}".format(ds.s_start))
            self._pause()

    # ---------- independent runs ----------
    def run_rrt(self):
        self.rrt_path = self.rrt_alg.build_tree(callback=self._on_tree_node)
        self.tree_lc.set_segments(self.rrt_alg.segments_list)
        if self.rrt_path:
            self.rrt_line.set_data(*zip(*self.rrt_path))
        self.ax_rrt.set_title("RRT done: {} nodes".format(len(self.rrt_alg.nodes_list)))
        self._pause()
        return self.rrt_path

    def run_dstar(self):
        a, b = self.ds_start, self.ds_goal
        self.dstarlite_alg = DStarLite(
            self.env.side_len, a, b, straight=10, diag=14,
            obstacles=self.env.blocked - {a, b},
        )
        path = self.dstarlite_alg.main(callback=self._on_dstar_step)
        if path is None:
            print("D* Lite: no path between", a, b)
            self.ax_ds.set_title("D* Lite: no path")
            return None
        self.trail = path
        self.trail_line.set_data(*zip(*path))
        self.ax_ds.set_title("D* Lite done: {} steps".format(len(path)))
        self._pause()
        return path

    def run(self):
        self.run_rrt()
        self.run_dstar()

    def plot(self, save_as=None):
        if save_as:
            self.fig.savefig(save_as, dpi=150, bbox_inches="tight")
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    env = Environment(side_len=100, cell_margin=0.7)
    sim = PlanningSimulator(env, live=True, pause_s=0.3, draw_every=1)
    sim.run()
    sim.plot()