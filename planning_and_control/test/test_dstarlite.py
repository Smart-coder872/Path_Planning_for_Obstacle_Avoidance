import pytest
from heapq import heappush
import numpy as np
from Planning_algorithms.dstarlite import DStarLite

class FakeDStarLite:
    def __init__(self):
        self.g = None
        self.rhs = None
        self.U = []
        self.k_m = None
        self.u = None
        
        self.side_len = 100
        self.s_start = (10, 10)
        self.s_goal = (70, 70)
        
        # TODO Redefine
        self.S = []

    def initalize(self):
        DStarLite.initalize(self)

    def pred(self, u):
        DStarLite.pred(self, u)
    
    def succ(self, u):
        DStarLite.succ(self, u)
    
    def calculate_key(self, s):
        DStarLite.calculate_key(self, s)
      
    def update_vertex(self, u):
        DStarLite.update_vertex(self, u)
      
    def compute_shortest_path(self):
        DStarLite.compute_shortest_path(self)
    
    @pytest.fixture
    def fake_dstar():
        return FakeDStarLite

    def test_initalize(fake_dstar):
        fake_dstar.initalize()
        assert fake_dstar.rhs[fake_dstar.s_goal] != None

        
