from heapq import heappush, heapify
import numpy as np
from bisect import bisect_left, bisect_right

class DStarLite:
  def __init__(self, side_len, s_start, s_goal):
    self.g = None
    self.rhs = None
    self.U = []
    self.k_m = None
    self.u = None
    self.new_costs = []
    
    self.side_len = side_len        #
    self.s_start = s_start          # starting robot position
    self.s_goal = s_goal            # final robot position
    
    # TODO Redefine
    self.S = []                     # list of possible positions

  # Heuristic and cost function (customizable as needed)
  def h(self, starting_vertex, ending_vertex):
    dx = abs(starting_vertex[0] - ending_vertex[0])
    dy = abs(starting_vertex[1] - ending_vertex[1])
    return self.side_len * (dx + dy)

  def c(self, vertex1, vertex2):
    pass #TODO define c
  
  # 
  def pred(self, u):
    i = bisect_left(u, strict = True)
    return self.U[i - 1]

  def succ(self, u):
    i = bisect_right(u, strict = True)
    return self.U[i]
  
  # 
  def calculate_key(self, s):
    return (
            min(self.g[s], self.rhs[s]) + self.h(self.s_start, s) + self.k_m,
            min(self.g[s], self.rhs[s])
           )

  # 
  def initalize(self):
    self.k_m = 0
    self.rhs = [np.inf] * len(self.S)
    self.rhs[self.s_goal] = 0
    self.g = self.rhs
  
    heappush(self.U, (self.s_goal, self.h(self.s_start, self.s_goal), 0))
  
  def update_vertex(self, u):
    #Check in u is in U list and return boolean
    vertex = True
    try:
      self.U.index(u)
    except ValueError: 
      vertex = False
  
    if self.g[u] != self.rhs[u] and vertex == True:
      self.U.append(u, self.calculate_key(u))
      heapify(self.U)
    elif self.g[u] != self.rhs[u] and vertex == False:
      heappush(self.U, (u, self.calculate_key(u)))
    elif self.g[u] == self.rhs[u] and vertex == True:
      self.U.remove(u)
      heapify(self.U)
  
  def compute_shortest_path(self):
    while self.U[0][1] < self.calculate_key(self.s_start) or self.rhs(self.s_start) > self.g(self.s_start): #TODO Test 
      self.u = self.U[0]
      k_old = self.U[0][1]
      k_new = self.calculate_key(self.u)

      if k_old < k_new:
        self.U.append(self.u, self.calculate_key(u))
        heapify(self.U)
      elif self.g[self.u] > self.rhs[self.u]:
        self.g[self.u] = self.rhs[self.u]
        self.U.remove(self.u)
        heapify(self.U)

        for s in self.pred(self.u):
          if s != self.s_goal:
            self.rhs[s] = min(self.rhs[s], self.c(s, self.u) + self.g[self.u])
            self.update_vertex(s)
      else: 
        g_old = np.inf
        self.g[self.u] = g_old

        for s in self.pred(self.u) or self.u:
          if self.rhs[self.g] == self.c(s, self.u) + g_old:
            if s != self.s_goal:
              for s_ in self.succ(s):
                self.rhs[s] =  self.c(s, s_) + self.g[s_]
          self.update_vertex(s)

  def update_edge_cost(self):
    
    self.new_costs = [] #TODO define new_costs
    return self.new_costs
  def main(self):
    s_last = self.s_start
    
    self.initalize()
    self.compute_shortest_path()

    edge_cost_list = []
    
    while self.s_start != self.s_goal:
      for s_ in self.succ(self.s_start):
        self.s_start = min(self.c(self.s_start, s_) + self.g[s_])
      #TODO Move robot? to s_start
      #TODO Scan graph for changed edge costs
      #TODO If any edge costs changed...
        self.k_m += self.h(s_last, self.s_start)
        for u, v in edge_cost_list: #TODO rename list and for all directed edges (u, v) with changed edge costs...
          c_old = self.c(u, v)
          #TODO Update the edge cost c(u, v)
          
          if c_old > self.c(u, v):
            if u != self.s_goal:
              self.rhs[u] = min(self.rhs[u], self.c(u, v) + self.g[v])
          elif self.rhs[u] == c_old + self.g[v]:
            if u != self.s_goal:
              for s_ in self.succ(u):
                self.rhs[u] = min(self.c(u, s_) + self.g[s_])
          self.update_vertex(u)
        self.compute_shortest_path()
