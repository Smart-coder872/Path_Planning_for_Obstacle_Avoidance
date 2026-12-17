import random
import math

from fakehelper import calc_distance, point_to_line


class RRT(object):
    """Creates an RRT search"""
    def __init__(self, side_len, num_obs, obstacle_props, start, end, nodes_list):
        self.side_len = side_len
        self.num_obs = num_obs
        self.obstacle_props = obstacle_props      # [[center, radius], ...]

        self.start = start
        self.end = end

        self.nodes_list = nodes_list              # [name, coordinates, parent name]
        self.segments_list = []

        self.path_nodes, self.path_segments = [], []

    def find_closest(self, point):
        d_list = [calc_distance(point, node[1]) for node in self.nodes_list]
        return min(range(len(d_list)), key=d_list.__getitem__)

    def obstacle_check(self, point):
        return any(calc_distance(point, c) <= r for c, r in self.obstacle_props)

    def gen_node(self):
        point_ok = False
        node_name = "q{}".format(len(self.nodes_list))

        while not point_ok:
            p_coords = (self.side_len * random.random(), self.side_len * random.random())
            parent = self.nodes_list[self.find_closest(p_coords)]

            d_x = p_coords[0] - parent[1][0]
            d_y = p_coords[1] - parent[1][1]
            vec_mag = math.sqrt(d_x**2 + d_y**2)
            if vec_mag == 0:
                continue

            node = (parent[1][0] + d_x / vec_mag, parent[1][1] + d_y / vec_mag)

            if not self.obstacle_check(node):
                point_ok = True

        self.nodes_list.append([node_name, node, parent[0]])
        self.segments_list.append([parent[1], node])

    def path_check(self, point):
        path_collisions = []
        for obs in self.obstacle_props:
            r_u, d_obs = point_to_line(point, self.end, obs[0])
            between = 0 <= r_u <= 1
            too_close = d_obs <= obs[1]
            path_collisions.append(between and too_close)
        return any(path_collisions)

    def gen_end_seg(self):
        self.segments_list.append([self.nodes_list[-1][1], self.end])

    def find_path(self):
        current = self.nodes_list[-1]
        self.path_nodes.append(current[1])

        for _, j in reversed(list(enumerate(self.nodes_list))):
            if current[2] == j[0]:
                self.path_nodes.insert(0, j[1])
                self.path_segments.insert(0, (j[1], current[1]))
                current = j

    def build_tree(self, max_iter=20000, callback=None):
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
        self.path_nodes, self.path_segments = [], []
        self.find_path()
        return self.path_nodes

    def gen_tree(self):
        """
        Generates the full graph / tree
        """
        done = False
        
        # Create nodes until path to goal is found
        while not done:
            self.gen_node()

            if not self.path_check(self.nodes_list[-1][1]):
                done = True

        #Add to list of segments
        self.gen_end_seg()

        # Add end node to list of nodes
        self.nodes_list.append(["q{}".format(len(self.nodes_list)), self.end, self.nodes_list[-1][0]])

        self.find_path()
        return self.path_nodes