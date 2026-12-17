from heapq import heappush, heappop
import numpy as np

INF = np.inf

# Integer edge costs (about 10 * 1 and 10 * sqrt(2)). With float costs, keys that are
# mathematically tied can differ by one ulp, which can end the search too early.
# Costs (and therefore g and rhs) are about 10x the old values. 14 only approximates
# 10 * sqrt(2), so paths can differ very slightly from the float version.
STRAIGHT, DIAG = 10, 14


class DStarLite:
    def __init__(self, side_len, s_start, s_goal, straight, diag, obstacles=()):
        self.side_len = side_len
        self.s_start = s_start
        self.s_goal = s_goal
        self.S = [(x, y) for x in range(side_len) for y in range(side_len)]

        self.straight = straight
        self.diag = diag

        self.g, self.rhs = {}, {}
        self.U = []                 # heap of (k1, k2, vertex)
        self.in_U = {}              # vertex -> current key (lazy deletion)
        self.k_m = 0
        self.u = None

        self.obstacles = set(obstacles)   # real world, unknown to the robot
        self.edge_costs = {}                        # known cost overrides {(u, v): cost}
        self.new_costs = []
        self.path = [s_start]

    # ---------- graph (8-connected) ----------
    def h(self, a, b):
        dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
        return STRAIGHT * max(dx, dy) + (DIAG - STRAIGHT) * min(dx, dy)     # octile distance

    def neighbors(self, u):
        x, y = u
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                n = (x + dx, y + dy)
                if 0 <= n[0] < self.side_len and 0 <= n[1] < self.side_len:
                    yield n

    def c(self, v1, v2):
        if (v1, v2) in self.edge_costs:
            return self.edge_costs[(v1, v2)]
        dx, dy = abs(v1[0] - v2[0]), abs(v1[1] - v2[1])
        if max(dx, dy) != 1:
            return INF
        return DIAG if dx and dy else STRAIGHT

    def pred(self, u):
        return list(self.neighbors(u))

    def succ(self, u):
        return list(self.neighbors(u))

    # ---------- algorithm ----------
    def calculate_key(self, s):
        m = min(self.g[s], self.rhs[s])
        return (m + self.h(self.s_start, s) + self.k_m, m)

    def initialize(self):
        #self.U, self.in_U, self.k_m = [], {}, 0
        self.g = {s: INF for s in self.S}
        self.rhs = {s: INF for s in self.S}
        self.rhs[self.s_goal] = 0
        key = self.calculate_key(self.s_goal)
        heappush(self.U, (*key, self.s_goal))
        self.in_U[self.s_goal] = key

    def update_vertex(self, u):
        if self.g[u] != self.rhs[u]:
            key = self.calculate_key(u)
            self.in_U[u] = key
            heappush(self.U, (*key, u))     # older entries become stale
        else:
            self.in_U.pop(u, None)

    def _clean_top(self):
        while self.U and self.in_U.get(self.U[0][2]) != self.U[0][:2]:
            heappop(self.U)

    def _min_rhs(self, s):
        return min(self.c(s, n) + self.g[n] for n in self.succ(s))

    def compute_shortest_path(self):
        while True:
            self._clean_top()
            if not self.U:
                break
            k_old = self.U[0][:2]
            # Keep going until the start is locally consistent. With ">" the loop could
            # stop before the start was ever expanded, leaving g[s_start] = inf.
            if not (k_old < self.calculate_key(self.s_start)
                    or self.rhs[self.s_start] != self.g[self.s_start]):
                break
            self.u = u = self.U[0][2]
            heappop(self.U)
            self.in_U.pop(u, None)
            k_new = self.calculate_key(u)

            if k_old < k_new:
                self.in_U[u] = k_new
                heappush(self.U, (*k_new, u))
            elif self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                for s in self.pred(u):
                    if s != self.s_goal:
                        self.rhs[s] = min(self.rhs[s], self.c(s, u) + self.g[u])
                    self.update_vertex(s)
            else:
                g_old = self.g[u]
                self.g[u] = INF
                for s in self.pred(u) + [u]:
                    if s != self.s_goal and (s == u or self.rhs[s] == self.c(s, u) + g_old):
                        self.rhs[s] = self._min_rhs(s)
                    self.update_vertex(s)

    def update_edge_cost(self):
        """Sensor: scan the 8 neighbors; return [(u, v, new_cost), ...] for newly blocked edges."""
        self.new_costs = []
        seen = set()

        def block(a, b):
            for e in ((a, b), (b, a)):
                if e not in seen and self.edge_costs.get(e) != INF:
                    seen.add(e)
                    self.new_costs.append((*e, INF))

        inside = lambda p: 0 <= p[0] < self.side_len and 0 <= p[1] < self.side_len
        for n in self.neighbors(self.s_start):
            if n in self.obstacles and self.edge_costs.get((self.s_start, n)) != INF:
                for m in self.neighbors(n):                # edges into/out of the obstacle
                    block(m, n)
                for sx in (-1, 1):                         # diagonals cutting n's corner
                    for sy in (-1, 1):
                        a, b = (n[0], n[1] + sy), (n[0] + sx, n[1])
                        if inside(a) and inside(b):
                            block(a, b)
        return self.new_costs

    def main(self, callback=None):
        s_last = self.s_start
        # Scan once before planning, so the first move is not made blind.
        # (initialize() does not touch edge_costs, so nothing else needs updating.)
        for u, v, cost in self.update_edge_cost():
            self.edge_costs[(u, v)] = cost
        self.initialize()
        self.compute_shortest_path()

        while self.s_start != self.s_goal:
            if self.g[self.s_start] == INF:
                return None                                 # no known path

            self.s_start = min(self.succ(self.s_start),
                               key=lambda s_: self.c(self.s_start, s_) + self.g[s_])
            self.path.append(self.s_start)                  # move robot

            changed = self.update_edge_cost()               # scan for changed costs
            if changed:
                self.k_m += self.h(s_last, self.s_start)
                s_last = self.s_start
                for u, v, new_c in changed:
                    c_old = self.c(u, v)
                    self.edge_costs[(u, v)] = new_c         # update c(u, v)
                    if c_old > new_c:
                        if u != self.s_goal:
                            self.rhs[u] = min(self.rhs[u], new_c + self.g[v])
                    elif self.rhs[u] == c_old + self.g[v]:
                        if u != self.s_goal:
                            self.rhs[u] = self._min_rhs(u)
                    self.update_vertex(u)
                self.compute_shortest_path()

            if callback:                                    # called once per robot move
                callback(self)

        return self.path