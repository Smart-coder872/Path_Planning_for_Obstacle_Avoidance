from heapq import heappush
import numpy as np

class DStarLite:
  def __init__(self):
    self.g = None
    self.rhs = None
    self.U = []
    self.k_m = None
    self.u = None
    
    #TODO Redefine
    self.s_start = None
    self.s_goal = None
    self.S = []
  
  def h(self, vertex_1, vertex_2): #TODO rename vertex1 and vertex2 (starting vertex and ending vertex?)
    pass #TODO define h

  def calculate_key(self, s):
    return (
            min(self.g[s], self.rhs[s]) + self.h(self.s_start, s) + self.k_m,
            min(self.g[s], self.rhs[s])
           )
  
  def initalize(self):
    self.rhs[self.s_goal] = 0
    self.k_m = 0
    for s in self.S
      self.rhs[s] = np.inf
      self.g[s] = self.rhs[s]
  
    heappush(self.U, (self.s_goal, self.h(self.s_start, self.s_goal), 0)
  
  def update_vertex(self, u):
    if self.g[u] =! self.rhs[u]: #TODO find a specific value in a list
      pass
    else if self.g[u] =! self.rhs[u]:
      heappush(self.U, (u, self.calculate_key(u)))
    else if self.g[u] == self.rhs[u]:
      pass
  
  def compute_shortest_path(self):
    while U[0][1] < self.calculate_key(self.s_start) or self.rhs(self.s_start) > self.g(self.s_start) #TODO Test 
      self.u = U[0]
      k_old = U[0][1]
      k_new = self.calculate_key(self.u)

      if k_old < k_new:
        pass
      else if self.g[u] > self.rhs[u]:
        self.g[u] = self.rhs[u]
        #TODO U.Remove u
        
  def main():
    pass
  
