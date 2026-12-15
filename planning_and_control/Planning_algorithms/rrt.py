import random
import math

# Helper functions
from helper_functions import calc_distance, point_to_line

class RRT(object):
    """Creates an RRT search"""
    def __init__(self, side_len, num_obs, obstacle_props, start, end, nodes_list):
        """Initializes the search"""
        self.side_len = side_len                      

        #Fixed positions
        self.num_obs = num_obs                       # number of obstacles
        self.obstacle_props = obstacle_props      # generate obstacle list
        self.start = start                          #starting position
        self.end = end                              #final position
        
        #Lists
        self.nodes_list = nodes_list                  
        self.segments_list = []                                     # list of node-to-node path segments
        self.path_nodes = []                                        # nodes/segments along the path
        self.path_segments = []
        
        self.find_path()                                                

    def find_closest(self, point):
        """
        Finds the closest existing tree node to a given point.

        ARGUMENTS
            point           Point to find closest node to

        OUTPUT
            ind             List index of closest node in tree
        """
        d_list = [calc_distance(point, node[1]) for node in self.nodes_list]

        return min(range(len(d_list)), key=d_list.__getitem__)

    def gen_node(self):
        """
        Generates a node in the graph
        """
        point_ok = False
        node_name = "q{}".format(len(self.nodes_list))

        while not point_ok:
            # generate random coordinates
            p_coords = (self.side_len*random.random(), self.side_len*random.random())

            # find parent node
            parent = self.nodes_list[self.find_closest(p_coords)]

            # print(parent)

            # x- and y-distances to random point from parent node
            d_x = p_coords[0] - parent[1][0]
            d_y = p_coords[1] - parent[1][1]

            # magnitude of vector to closest node
            vec_mag = math.sqrt((d_x**2) + (d_y**2))

            # get new node coordinates by adding unit vector components to parent coordinates
            node = (parent[1][0] + d_x/vec_mag,
                    parent[1][1] + d_y/vec_mag)

            # if newly created node
            if self.obstacle_check(node):
                pass
            else:
                point_ok = True

        self.nodes_list.append([node_name, node, parent[0]])
        self.segments_list.append([parent[1], node])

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

    def path_check(self, point):
        """
        Checks for a clear straight-line path from a node to the end point.

        ARGUMENTS
            point       Point to check; tuple

        OUTPUT
            Collision condition; boolean (true if collision(s) present)
        """
        # empty list to hold collision conditions between path and individual obstacles
        path_collisions = []

        # check for collision with each obstacle
        for obs in self.obstacle_props:
            too_close, between = False, False

            # return tangent distance and intersection ratio between obstacle center and path to end
            r_u, d_obs = point_to_line(point, self.end, obs[0])

            # determine if line segment and tangent through obstacle center intersect within segment bounds
            if 0 <= r_u <= 1:
                between = True

            # determine if intersection distance is smaller than obstacle radius
            if d_obs <= obs[1]:
                too_close = True

            # path is blocked if intersection is both:
            #   a) within segment bounds
            #   b) closer to obstacle center than obstacle radius length
            if between and too_close:
                path_collisions.append(True)
            else:
                path_collisions.append(False)

        return any(path_collisions)

    def gen_end_seg(self):
        """
        Generates final path segment and adds to list of segments.
        """

        self.segments_list.append([self.nodes_list[-1][1], self.end])

    def find_path(self):
        """
        Works backward through the list of points to find the path from start to finish.
        """
        current = self.nodes_list[-1]               # set end as current node
        self.path_nodes.append(current[1])          # append end coordinates to list of path nodes

        for _, j in reversed(list(enumerate(self.nodes_list))):
            if current[2] == j[0]:
                self.path_nodes.insert(0, j[1])
                self.path_segments.insert(0, (j[1], current[1]))
                current = j
    
    def build_tree(self, max_iter=20000, callback=None): #TODO: justify modifications from original gen_tree() function
        # Builds each node individually
        for _ in range(max_iter):
            self.gen_node()
            if callback:                          # NEW
                callback(self)
            if not self.path_check(self.nodes_list[-1][1]):
                break
        else:
            raise RuntimeError("RRT failed to reach the goal")

        self.gen_end_seg()
        self.nodes_list.append(["q{}".format(len(self.nodes_list)), self.end,
                                self.nodes_list[-1][0]])
        self.find_path()
        return self.path_nodes