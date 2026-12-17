"""Side-by-side simulation of RRT and D* Lite path planning.

Both planners work in the same randomly generated world of circular
obstacles. RRT searches the continuous space, while D* Lite searches a
grid built from the same obstacles. Progress is drawn with matplotlib.
"""

import random
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from helper_functions import calc_distance, point_to_line
from rrt import RRT
from dstarlite import DStarLite


class Environment:
    """Shared world of obstacles, start, and goal.

    Holds no planning logic, so both planners get the same problem.

    Attributes:
        side_len: Side length of the square world. Must be an int.
        cell_margin: Extra clearance added to each obstacle radius
            when building the grid.
        num_obs: Number of obstacles.
        obstacle_props: List of obstacles, each as [center, radius].
        start: Start position as (x, y).
        end: Goal position as (x, y).
        blocked: Set of grid cells covered by obstacles.
    """

    def __init__(self, side_len=100, cell_margin=0.7):
        """Generate a random world."""
        self.side_len = side_len
        self.cell_margin = cell_margin
        self.num_obs = random.randint(15, 25)
        self.obstacle_props = self.gen_obstacles(self.num_obs)
        self.start, self.end = self.gen_start_end()
        self.blocked = self.circles_to_cells()

    def gen_obstacles(self, num):
        """Generate random circular obstacles that do not overlap.

        Args:
            num: Number of obstacles to create.

        Returns:
            List of [center, radius] pairs.
        """
        obstacles = []
        while len(obstacles) < num:
            center = (self.side_len * random.random(),
                      self.side_len * random.random())
            radius = 10 * random.random()

            # Keep the circle only if it clears all existing ones.
            if all(calc_distance(center, c) >= radius + r
                   for c, r in obstacles):
                obstacles.append([center, radius])
        return obstacles

    def obstacle_check(self, point):
        """Return True if a point is inside or touching an obstacle."""
        return any(calc_distance(point, c) <= r
                   for c, r in self.obstacle_props)

    def gen_start_end(self):
        """Pick a random, collision-free start and goal.

        The start is drawn from the range 10 to 30 on both axes and the
        goal from 70 to 90. These ranges assume side_len is 100.

        Returns:
            Tuple of (start, end), each as (x, y).
        """
        # Resample each point until it lands in free space.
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
        """Convert the circular obstacles to blocked grid cells.

        Returns:
            Set of (x, y) integer cells within cell_margin of an
            obstacle.
        """
        m = self.cell_margin
        return {(x, y)
                for x in range(self.side_len)
                for y in range(self.side_len)
                if any(calc_distance((x, y), c) <= r + m
                       for c, r in self.obstacle_props)}

    def cell(self, p):
        """Return the grid cell nearest to a point, within bounds."""
        clamp = lambda v: min(self.side_len - 1, max(0, round(v)))
        return (clamp(p[0]), clamp(p[1]))


class PlanningSimulator:
    """Run RRT and D* Lite on one environment and plot both.

    Attributes:
        env: The shared environment
        live: Whether to animate the searches as they run.
        pause_s: Length of each animation pause, in seconds
        draw_every: Animation interval, in RRT nodes or D* Lite path
            points.
    """

    def __init__(self, env, live=True, pause_s=0.1, draw_every=20):
        """Set up both planners and the figure."""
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

        # D* Lite works purely on the grid, from start to goal.
        self.ds_start = env.cell(env.start)
        self.ds_goal = env.cell(env.end)
        self.dstarlite_alg = None  # Created in run_dstar().
        self.trail = []

        self.init_plot()

    # ---------- plotting ----------
    def draw_world(self, ax, title):
        """Draw the obstacles, start, and goal on one set of axes."""
        env = self.env
        for (cx, cy), r in env.obstacle_props:
            ax.add_patch(plt.Circle((cx, cy), r, color="gray",
                                    alpha=0.5, zorder=1))
        ax.plot(*env.start, "go", ms=10, zorder=6, label="Start")
        ax.plot(*env.end, "r*", ms=15, zorder=6, label="Goal")
        ax.set_xlim(0, env.side_len)
        ax.set_ylim(0, env.side_len)
        ax.set_aspect("equal")
        ax.set_title(title)

    def init_plot(self):
        """Create both panels and the artists updated during the run."""
        if self.live:
            plt.ion()  # Interactive mode keeps drawing non-blocking.
        self.fig, (self.ax_rrt, self.ax_ds) = plt.subplots(
            1, 2, figsize=(14, 7))

        # Left panel: the RRT tree and its final path.
        self.draw_world(self.ax_rrt, "RRT")
        self.tree_lc = LineCollection(
            [], colors="lightblue", linewidths=0.6, zorder=2)
        self.ax_rrt.add_collection(self.tree_lc)
        (self.rrt_line,) = self.ax_rrt.plot(
            [], [], color="blue", lw=1.5, zorder=3, label="RRT path")
        self.ax_rrt.legend(loc="upper left", fontsize=8)

        # Right panel: discovered cells, robot trail, and robot.
        self.draw_world(self.ax_ds, "D* Lite")
        self.disc_scatter = self.ax_ds.scatter(
            [], [], color="black", s=6, alpha=0.5, zorder=4,
            label="Discovered obstacle cells")
        (self.trail_line,) = self.ax_ds.plot(
            [], [], color="red", lw=2, zorder=5, label="D* Lite path")
        (self.robot_dot,) = self.ax_ds.plot(
            [], [], "mo", ms=8, zorder=7, label="Robot")
        self.ax_ds.legend(loc="upper left", fontsize=8)

    def pause(self):
        """Pause so the figure can redraw, if animating."""
        if self.live:
            plt.pause(self.pause_s)

    # ---------- callbacks ----------
    def on_tree_node(self, rrt):
        """Redraw the RRT tree every draw_every nodes.

        Args:
            rrt: The RRT instance that just added a node.
        """
        if len(rrt.nodes_list) % self.draw_every == 0:
            self.tree_lc.set_segments(rrt.segments_list)
            self.ax_rrt.set_title(
                "RRT: {} nodes".format(len(rrt.nodes_list)))
            self.pause()

    def on_dstar_step(self, ds):
        """Update the D* Lite panel after a robot step.

        Args:
            ds: The DStarLite instance being run.
        """
        self.trail_line.set_data(*zip(*ds.path))
        self.robot_dot.set_data([ds.s_start[0]], [ds.s_start[1]])

        # Obstacle cells the robot has found, shown by edges into them
        # that now have infinite cost.
        known = {v for (_, v), c in ds.edge_costs.items()
                 if c == np.inf and v in ds.obstacles}
        if known:
            self.disc_scatter.set_offsets(list(known))

        # Artists update every step; the screen redraws less often.
        if len(ds.path) % self.draw_every == 0:
            self.ax_ds.set_title("D* Lite: robot at {}".format(ds.s_start))
            self.pause()

    # ---------- independent runs ----------
    def run_rrt(self):
        """Run RRT and plot the result.

        Returns:
            List of (x, y) points along the path.
        """
        self.rrt_path = self.rrt_alg.gen_tree(callback=self.on_tree_node)

        # Draw any nodes added since the last animated frame.
        self.tree_lc.set_segments(self.rrt_alg.segments_list)
        if self.rrt_path:
            self.rrt_line.set_data(*zip(*self.rrt_path))
        self.ax_rrt.set_title(
            "RRT done: {} nodes".format(len(self.rrt_alg.nodes_list)))
        self.pause()
        return self.rrt_path

    def run_dstar(self):
        """Run D* Lite and plot the result.

        Returns:
            List of grid cells traveled, or None if there is no path.
        """
        a, b = self.ds_start, self.ds_goal

        # The margin could cover the start or goal cell, so free both.
        self.dstarlite_alg = DStarLite(
            self.env.side_len, a, b, straight=10, diag=14,
            obstacles=self.env.blocked - {a, b},
        )
        path = self.dstarlite_alg.main(callback=self.on_dstar_step)
        if path is None:
            print("D* Lite: no path between", a, b)
            self.ax_ds.set_title("D* Lite: no path")
            return None
        self.trail = path
        self.trail_line.set_data(*zip(*path))
        self.ax_ds.set_title("D* Lite done: {} steps".format(len(path)))
        self.pause()
        return path

    def run(self):
        """Run RRT, then D* Lite."""
        self.run_rrt()
        self.run_dstar()

    def plot(self, save_as=None):
        """Show the final figure until the window is closed.

        Args:
            save_as: Optional file path for saving the figure.
        """
        if save_as:
            self.fig.savefig(save_as, dpi=150, bbox_inches="tight")
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    env = Environment(side_len=100, cell_margin=0.7)
    # Redraw on every node and step to make each search easy to follow.
    sim = PlanningSimulator(env, live=True, pause_s=0.3, draw_every=1)
    sim.run()
    sim.plot()