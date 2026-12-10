import random
from helper_functions import calc_distance
from rrt import RRT
from dstarlite import DStarLite

class PlanningSimulator:
    def __init__(self):
        """Initializes the search"""
        self.gen_tree()  

        start, end = self.gen_start_end()
        side_len = 100

        self.rrt_alg = RRT(
            side_len = side_len,
            num_obs = random.randint(15, 25),                       # number of obstacles
            obstacle_props = self.gen_obstacles(self.num_obs),      # generate obstacle list
        
            # start and end points
            start = start, 
            end = end,                 

            nodes_list = [['q0', start, 'None']]              # list of nodes in tree
                                                                        # [Node name, node coordinates, parent node]

        )

        self.dstarlite_alg = DStarLite(
            side_len = side_len,
            s_start = start,
            s_goal = end
        )
                                   
#Generate obstacles    
    def gen_obstacles(self, num):
        """
        Generates a given number of circular objects
    
        ARGUMENTS
            num             Number of obstacles to generate; integer
        """
        obstacles = []
    
        while len(obstacles) < num:
            overlap = []
    
            center = (self.side_len*random.random(), self.side_len*random.random())
            radius = 10*random.random()
    
            # iterate over obstacle list to check for collisions
            for _, props in enumerate(obstacles):
                if calc_distance(center, props[0]) >= radius + props[1]:
                    overlap.append(False)
                else:
                    overlap.append(True)
    
            if any(overlap):
                pass
            else:
                obstacles.append([center, radius])
    
        return obstacles
    
    def obstacle_check(self, point):
        """
        Checks whether a point is inside any of the obstacles.

        ARGUMENTS
            point           Point to check; tuple

        OUTPUT
            collision       Collision condition; boolean (true if collision exists)
        """

        for _, props in enumerate(self.obstacle_props):
            if calc_distance(point, props[0]) <= props[1]:
                return True
            else:
                pass

        return False

    def gen_start_end(self):
        """
        Generates start/end nodes in the RRT space and checks for collisions with obstacles.

        OUTPUT
            start           Start point; tuple
            end             End point/goal; tuple
        """
        start_ok, end_ok = False, False

        while not start_ok:
            start = (10 + 20*random.random(), 10 + 20*random.random())

            if self.obstacle_check(start):
                pass
            else:
                start_ok = True

        while not end_ok:
            end = (70 + 20*random.random(), 70 + 20*random.random())

            if self.obstacle_check(end):
                pass
            else:
                end_ok = True

        return start, end

# Output visuals
    def gen_tree(self):
        """
        Generates the full graph / tree
        """
        done = False

        while not done:
            self.gen_node()

            if not self.path_check(self.nodes_list[-1][1]):
                done = True

        self.gen_end_seg()

        self.nodes_list.append(["q{}".format(len(self.nodes_list)), self.end, self.nodes_list[-1][0]])

# Main Loop
sim = PlanningSimulator()
sim.rrt_alg.main()
sim.dstarlite.main()