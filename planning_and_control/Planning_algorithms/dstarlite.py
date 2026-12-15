from heapq import heappush, heappop, heapify
import numpy as np

class DStarLite:
  def __init__(self, side_len, s_start, s_goal, straight, diag, obstacles=()): #Set straight 10 and diag 14
    self.side_len = side_len
    self.s_start = s_start
    self.s_goal = s_goal
    self.S = [(x, y) for x in range(side_len) for y in range(side_len)]

    self.straight = straight
    self.diag = diag
    
    self.g = {s: np.inf for s in self.S}
    self.rhs = {s: np.inf for s in self.S}

    self.U = []                 # heap of (k1, k2, vertex)
    self.k_m = 0
    self.u = None

    self.obstacles = set(obstacles)             #remove duplicates
    self.edge_costs = {}                        # known cost overrides {(u, v): cost}
    self.new_costs = []
    self.robot_pos = [s_start]
    
  #Find vertices that surround the current vertex u
  def neighbors(self, u):
    x, y = u
    
    for dx in (-1, 0, 1):
      for dy in (-1, 0, 1):
        
        if dx == 0 and dy == 0:
          continue
        
        n = (x + dx, y + dy)
        
        if 0 <= n[0] < self.side_len and 0 <= n[1] < self.side_len:
          yield n
  
  # Heuristic and cost function (customizable as needed)
      # ---------- graph (8-connected) ----------
  def h(self, starting_vertex, ending_vertex):
    dx = abs(starting_vertex[0] - ending_vertex[0])
    dy = abs(starting_vertex[1] - ending_vertex[1])
    
    return self.straight * max(dx, dy) + (self.diag - self.straight) * min(dx, dy)     # octile distance


  def c(self, vertex1, vertex2):
    if (vertex1, vertex2) in self.edge_costs:
      return self.edge_costs[(vertex1, vertex2)]

    dx = abs(vertex1[0] - vertex2[0])
    dy = abs(vertex1[1] - vertex2[1])
    
    if max(dx, dy) != 1:
      return np.inf

    return self.diag if dx and dy else self.straight
    
  
  # Vertex predecessor and successor functions
  def pred(self, u):
    return list(self.neighbors(u))

  def succ(self, u):
    return list(self.neighbors(u))
  
  # Calculate vertex priority
  def calculate_key(self, s):
    return (
            min(self.g[s], self.rhs[s]) + self.h(self.s_start, s) + self.k_m,
            min(self.g[s], self.rhs[s])
           )

  # 
  def initialize(self):
    self.rhs[self.s_goal] = 0
    heappush(self.U, ((self.h(self.s_start, self.s_goal), 0), self.s_goal)) #TODO: Explain why the key is first

  #
  def update_vertex(self, u):
    vertex_pos = self.find(u) #TODO: Explain find instead of index
  
    if self.g[u] != self.rhs[u] and vertex_pos != None:
      self.U[vertex_pos] = (self.calculate_key(u), u)
      heapify(self.U)

    elif self.g[u] != self.rhs[u] and vertex_pos == None:
      heappush(self.U, (self.calculate_key(u), u))

    elif self.g[u] == self.rhs[u] and vertex_pos != None:
      self.U[vertex_pos] = self.U[-1]
      self.U.pop()
      heapify(self.U)

  #
  def compute_shortest_path(self):
    while self.U and (self.U[0][0] < self.calculate_key(self.s_start) 
                      or
                      self.rhs[self.s_start] > self.g[self.s_start]): #The self.U and prevents error when heap is empty
      u = self.U[0][1]
      k_old = self.U[0][0]
      k_new = self.calculate_key(u)

      if k_old < k_new:
        self.U[0] = (k_new, u)
        heapify(self.U)
      
      elif self.g[u] > self.rhs[u]:
        self.g[u] = self.rhs[u]
        self.U[u] = self.U[-1]
        heappop(self.U)

        for s in self.pred(u): #TODO: research {u}
          if s != self.s_goal:
            self.rhs[s] = min(self.rhs[s], self.c(s, u) + self.g[u])
          self.update_vertex(s)
      else: 
        g_old = self.g[u]
        self.g[u] = np.inf

        for s in self.pred(u): #TODO: research {u}
          if self.rhs[s] == self.c(s, self.u) + g_old:
            if s != self.s_goal:
              for s_ in self.succ(s):
                self.rhs[s] =  self.c(s, s_) + self.g(s_)
          self.update_vertex(s)

  def update_edge_cost(self):
        """Sensor: scan the 8 neighbors; return [(u, v, new_cost), ...] for newly blocked edges."""
        self.new_costs = []
        seen = set() #TODO: What is set?

        def block(a, b):
            for cost in ((a, b), (b, a)):
                if cost not in seen and self.edge_costs.get(cost) != np.inf:
                    seen.add(cost)
                    self.new_costs.append((*cost, np.inf))

        inside = lambda p: 0 <= p[0] < self.side_len and 0 <= p[1] < self.side_len
        for n in self.neighbors(self.s_start):
            if n in self.obstacles and self.edge_costs.get((self.s_start, n)) != np.inf:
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
    for u, v, cost in self.update_edge_cost():
      self.edge_costs[(u, v)] = cost
    self.initialize()
    self.compute_shortest_path()
    
    while self.s_start != self.s_goal:
      #Return none is there is no known path
      if self.g[self.s_start] == np.inf:
        return None                             
      

      self.s_start = min(self.succ(self.s_start), key=lambda s_: self.c(self.s_start, s_) + self.g[s_])
      self.robot_pos.append(self.s_start)

      updated = self.update_edge_cost() #Scan graph for changed edge costs
      #If any edge costs changed...
      if updated:
        self.k_m += self.h(s_last, self.s_start)
        s_last = self.s_start

        for new_u, new_v, new_cost in updated:
          c_old = self.c(new_u, new_v)
          self.edge_costs[(new_u, new_v)] = new_cost #Update the edge cost c(u, v)
          
          if c_old > self.c(u, v):
            if u != self.s_goal:
              self.rhs[u] = min(self.rhs[u], self.c(u, v) + self.g[v])
          elif self.rhs[u] == c_old + self.g[v]:
            if u != self.s_goal:
              self.rhs[u] = min(self.succ(u), key=lambda s_: self.c(u, s_) + self.g[s_])
          
          self.update_vertex(u)
        self.compute_shortest_path()

      if callback:
        callback(self)

    return self.robot_pos