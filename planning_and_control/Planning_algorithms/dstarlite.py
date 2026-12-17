"""D* Lite path planner on an 8-connected grid.

Follows the optimized version of D* Lite (Koenig and Likhachev, 2002).
The search runs backward from the goal, and the robot replans as it
senses obstacles in its 8 neighboring cells.
"""

from heapq import heappush, heappop, heapify
import numpy as np


class DStarLite:
    """D* Lite planner for a robot on a square grid.

    Each cell s has two cost-to-goal estimates: g[s], the current
    value, and rhs[s], a one-step lookahead built from its neighbors.
    A cell is inconsistent, and belongs in the queue U, when the two
    differ.

    Attributes:
        side_len: Number of cells along each side of the grid.
        s_start: Current robot cell as (x, y).
        s_goal: Goal cell as (x, y).
        S: List of all cells in the grid.
        straight: Cost of a horizontal or vertical move.
        diag: Cost of a diagonal move.
        g: Cost-to-goal estimate for each cell.
        rhs: One-step lookahead cost for each cell.
        U: Priority queue (heap) of ((k1, k2), vertex) entries.
        k_m: Key offset that grows as the robot moves.
        obstacles: Set of truly blocked cells, revealed by sensing.
        edge_costs: Known cost overrides as {(u, v): cost}.
        new_costs: Edge changes found by the latest sensor scan.
        path: Cells the robot has visited, in order.
    """

    def __init__(self, side_len, s_start, s_goal, straight, diag,
                 obstacles=()):
        """Set up the grid, costs, and empty queue.

        Args:
            side_len: Number of cells along each side of the grid.
            s_start: Start cell as (x, y).
            s_goal: Goal cell as (x, y).
            straight: Cost of a straight move, typically 10.
            diag: Cost of a diagonal move, typically 14 (about
                10 times the square root of 2).
            obstacles: Iterable of blocked cells.
        """
        self.side_len = side_len
        self.s_start = s_start
        self.s_goal = s_goal
        self.S = [(x, y) for x in range(side_len) for y in range(side_len)]

        self.straight = straight
        self.diag = diag

        # Every cost starts out unknown (infinite).
        self.g = {s: np.inf for s in self.S}
        self.rhs = {s: np.inf for s in self.S}

        self.U = []
        self.k_m = 0

        # A set removes duplicates and gives fast membership tests.
        self.obstacles = set(obstacles)
        self.edge_costs = {}
        self.new_costs = []

        self.path = [s_start]

    def neighbors(self, u):
        """Yield the cells around u that lie inside the grid."""
        x, y = u

        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):

                # Skip u itself.
                if dx == 0 and dy == 0:
                    continue

                n = (x + dx, y + dy)

                if 0 <= n[0] < self.side_len and 0 <= n[1] < self.side_len:
                    yield n

    # ---------- graph (8-connected) ----------
    def h(self, starting_vertex, ending_vertex):
        """Return the octile distance between two cells."""
        dx = abs(starting_vertex[0] - ending_vertex[0])
        dy = abs(starting_vertex[1] - ending_vertex[1])

        # Diagonals cover the shorter axis, straight moves the rest.
        return (self.straight * max(dx, dy)
                + (self.diag - self.straight) * min(dx, dy))

    def c(self, vertex1, vertex2):
        """Return the cost of moving from vertex1 to vertex2.

        Known overrides take priority. Cells that are not adjacent have
        infinite cost.
        """
        if (vertex1, vertex2) in self.edge_costs:
            return self.edge_costs[(vertex1, vertex2)]

        dx = abs(vertex1[0] - vertex2[0])
        dy = abs(vertex1[1] - vertex2[1])

        if max(dx, dy) != 1:
            return np.inf

        return self.diag if dx and dy else self.straight

    # The grid is undirected, so predecessors and successors match.
    def pred(self, u):
        """Return the predecessors of u."""
        return list(self.neighbors(u))

    def succ(self, u):
        """Return the successors of u."""
        return list(self.neighbors(u))

    def calculate_key(self, s):
        """Return the queue priority of s as a (k1, k2) tuple.

        Smaller keys are processed first. k1 estimates the cost of a
        path through s, and k2 breaks ties.
        """
        return (
            min(self.g[s], self.rhs[s]) + self.h(self.s_start, s) + self.k_m,
            min(self.g[s], self.rhs[s])
        )

    def initialize(self):
        """Start the search by queueing the goal."""
        self.rhs[self.s_goal] = 0

        # heapq compares tuples item by item, so putting the key
        # first orders the heap by priority. The cell only breaks ties.
        heappush(self.U,
                 ((self.h(self.s_start, self.s_goal), 0), self.s_goal))

    def find(self, u):
        """Return the heap index of cell u, or None if not queued."""
        for i, (_, vertex) in enumerate(self.U):
            if vertex == u:
                return i
        return None

    def update_vertex(self, u):
        """Add, re-key, or remove u to match its consistency."""
        # find() is meant to search by vertex alone. list.index() would
        # need the whole (key, vertex) entry, and it raises ValueError
        # instead of returning None when the entry is missing.
        vertex_pos = self.find(u)

        # Inconsistent and already queued: refresh its key.
        if self.g[u] != self.rhs[u] and vertex_pos is not None:
            self.U[vertex_pos] = (self.calculate_key(u), u)
            heapify(self.U)

        # Inconsistent and not queued: add it.
        elif self.g[u] != self.rhs[u] and vertex_pos is None:
            heappush(self.U, (self.calculate_key(u), u))

        # Consistent but still queued: remove it.
        elif self.g[u] == self.rhs[u] and vertex_pos is not None:
            self.U[vertex_pos] = self.U[-1]
            self.U.pop()
            heapify(self.U)

    def compute_shortest_path(self):
        """Process queued cells until the start's cost is settled."""
        # Testing self.U first avoids indexing an empty heap.
        while self.U and (self.U[0][0] < self.calculate_key(self.s_start)
                          or
                          self.rhs[self.s_start] > self.g[self.s_start]):
            u = self.U[0][1]
            k_old = self.U[0][0]
            k_new = self.calculate_key(u)

            # The stored key is out of date: re-queue with the new one.
            if k_old < k_new:
                self.U[0] = (k_new, u)
                heapify(self.U)

            # Overconsistent (g > rhs): a cheaper route was found.
            elif self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                heappop(self.U)

                # The paper's "union of Pred(u) and {u}" means the
                # predecessors plus u itself. This branch only needs
                # the predecessors.
                for s in self.pred(u):
                    if s != self.s_goal:
                        self.rhs[s] = min(self.rhs[s],
                                          self.c(s, u) + self.g[u])
                    self.update_vertex(s)

            # Otherwise the old cost is no longer valid: reset it and
            # repair every cell that relied on it.
            else:
                g_old = self.g[u]
                self.g[u] = np.inf

                # This branch needs Pred(u) and also u itself, because
                # u must be rechecked and re-queued too.
                for s in self.pred(u) + [u]:
                    if self.rhs[s] == self.c(s, u) + g_old:
                        if s != self.s_goal:
                            self.rhs[s] = min(
                                self.c(s, s_) + self.g[s_]
                                for s_ in self.succ(s))
                    self.update_vertex(s)

    def update_edge_cost(self):
        """Sense the 8 neighbors and report newly blocked edges.

        Returns:
            List of (u, v, new_cost) tuples.
        """
        self.new_costs = []
        # A set holds unique items, so no directed edge is added twice.
        seen = set()

        def block(a, b):
            """Record edge a-b as blocked in both directions."""
            for cost in ((a, b), (b, a)):
                if cost not in seen and self.edge_costs.get(cost) != np.inf:
                    seen.add(cost)
                    self.new_costs.append((*cost, np.inf))

        # True if point p lies on the grid.
        def inside(p):
            return (0 <= p[0] < self.side_len
                    and 0 <= p[1] < self.side_len)

        for n in self.neighbors(self.s_start):
            if (n in self.obstacles
                    and self.edge_costs.get((self.s_start, n)) != np.inf):
                # Block every edge into or out of the obstacle.
                for m in self.neighbors(n):
                    block(m, n)
                # Block diagonals that would clip the obstacle's corner.
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        a, b = (n[0], n[1] + sy), (n[0] + sx, n[1])
                        if inside(a) and inside(b):
                            block(a, b)
        return self.new_costs

    def main(self, callback=None):
        """Drive the robot to the goal, replanning as it goes.

        Args:
            callback: Optional function called with this planner after
                each step.

        Returns:
            List of visited cells, or None if no path is known.
        """
        s_last = self.s_start

        # Apply what the robot can sense before the first plan.
        for u, v, cost in self.update_edge_cost():
            self.edge_costs[(u, v)] = cost
        self.initialize()
        self.compute_shortest_path()

        while self.s_start != self.s_goal:
            # Stop if there is no known path.
            if self.rhs[self.s_start] == np.inf:
                return None

            # Move to the neighbor with the lowest total cost to goal.
            self.s_start = min(
                self.succ(self.s_start),
                key=lambda s_: self.c(self.s_start, s_) + self.g[s_])
            self.path.append(self.s_start)

            updated = self.update_edge_cost()
            if updated:
                # Raise new keys by the distance moved, so old queue
                # entries do not all need to be recalculated.
                self.k_m += self.h(s_last, self.s_start)
                s_last = self.s_start

                for new_u, new_v, new_cost in updated:
                    c_old = self.c(new_u, new_v)
                    self.edge_costs[(new_u, new_v)] = new_cost

                    if c_old > self.c(new_u, new_v):
                        if new_u != self.s_goal:
                            self.rhs[new_u] = min(
                                self.rhs[new_u],
                                self.c(new_u, new_v) + self.g[new_v])
                    elif self.rhs[new_u] == c_old + self.g[new_v]:
                        if new_u != self.s_goal:
                            self.rhs[new_u] = min(
                                self.c(new_u, s_) + self.g[s_]
                                for s_ in self.succ(new_u))

                    self.update_vertex(new_u)
                self.compute_shortest_path()

            if callback:
                callback(self)

        return self.path