import numpy as np
from heapq import heappush, heapify

class ScratchPaper:
    def __init__(self):
        self.g = None  # Initialize with a fixed size, adjust as needed
        self.rhs = None
        self.U = []
        self.S = [2, 5, 1, 6]
        self.k_m = None
        self.u = None
        
        #self.side_len = side_len
        #self.s_start = s_start
        #self.s_goal = s_goal
        
        # TODO Redefine
        #self.S = []

    def initalize(self): 
        self.g = [np.inf] * len(self.S)
    
    def result(self):
        print(self.g)
    
    def bisect(self, u):
        self.S
    def heap(self):
        for i in range (len(self.S)):
            heappush(self.U, (self.S[i], 0, 0))
sp = ScratchPaper()
    
sp.initalize()
#sp.result()
sp.bisect(2)
sp.heap()
print(sp.U)