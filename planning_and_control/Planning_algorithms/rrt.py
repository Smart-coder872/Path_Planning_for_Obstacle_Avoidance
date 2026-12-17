"""Rapidly-exploring Random Tree (RRT) planner for 2D environments.

The tree grows from a start position inside a square workspace with
circular obstacles until a node has a clear straight line to the goal.
"""

import random
import math

# Local geometry helpers
from helper_functions import calc_distance, point_to_line


class RRT(object):
    """Build an RRT tree

    Attributes:
        side_len: Side length of the square workspace
        num_obs: Number of obstacles
        obstacle_props: List of obstacles, each as (center, radius)
        start: Start position as (x, y)
        end: Goal position as (x, y)
        nodes_list: Tree nodes, each as [name, (x, y), parent_name].
        segments_list: All tree edges, each as [parent_xy, child_xy].
        path_nodes: Coordinates along the path traced by find_path().
        path_segments: Edges along that path, each as (from_xy, to_xy).
    """

    def __init__(self, side_len, num_obs, obstacle_props, start, end,
                 nodes_list):
        """Initialize the tree data.

        nodes_list must already contain the start node.
        """
        self.side_len = side_len

        # Problem definition, fixed for the duration of the search.
        self.num_obs = num_obs
        self.obstacle_props = obstacle_props
        self.start = start
        self.end = end

        # Tree and solution data.
        self.nodes_list = nodes_list
        self.segments_list = []
        self.path_nodes = []
        self.path_segments = []

        # Initialize the path from the last node in nodes_list.
        self.find_path()

    def find_closest(self, point):
        """Find the existing tree node closest to a point.

        Args:
            point: Query position as (x, y).

        Returns:
            Index in nodes_list of the closest node.
        """
        d_list = [calc_distance(point, node[1]) for node in self.nodes_list]

        return min(range(len(d_list)), key=d_list.__getitem__)

    def obstacle_check(self, point):
        """Check whether a point is inside any obstacle.

        Args:
            point: Position to check as (x, y).

        Returns:
            True if the point collides with an obstacle, else False.
        """
        for _, props in enumerate(self.obstacle_props):
            if calc_distance(point, props[0]) <= props[1]:
                return True
            else:
                pass

        return False

    def gen_node(self):
        """Grow the tree by one collision-free node.

        Sample a random point, then step one unit toward it from the
        closest existing node. Resample until the new node lies outside
        every obstacle. Only the node is checked, not the edge to it.
        """
        point_ok = False
        node_name = "q{}".format(len(self.nodes_list))

        while not point_ok:
            # Sample a random point in the workspace.
            p_coords = (self.side_len*random.random(),
                        self.side_len*random.random())

            # The closest existing node becomes the parent.
            parent = self.nodes_list[self.find_closest(p_coords)]

            # Vector components from the parent to the sampled point.
            d_x = p_coords[0] - parent[1][0]
            d_y = p_coords[1] - parent[1][1]

            vec_mag = math.sqrt((d_x**2) + (d_y**2))

            # Add the unit vector to the parent
            node = (parent[1][0] + d_x/vec_mag,
                    parent[1][1] + d_y/vec_mag)

            # Accept the node only if it does not collide with an obstacle
            if self.obstacle_check(node):
                pass
            else:
                point_ok = True

        self.nodes_list.append([node_name, node, parent[0]])
        self.segments_list.append([parent[1], node])

    def gen_end_seg(self):
        """Add the final edge from the newest node to the goal."""
        self.segments_list.append([self.nodes_list[-1][1], self.end])

    def find_path(self):
        """Trace parent links back from the newest node.

        Results are stored in path_nodes and path_segments, ordered
        from start to finish.
        """
        current = self.nodes_list[-1] # set end as current node
        self.path_nodes.append(current[1]) # append end coordinates to list of path nodes

        for _, j in reversed(list(enumerate(self.nodes_list))):
            if current[2] == j[0]:
                self.path_nodes.insert(0, j[1])
                self.path_segments.insert(0, (j[1], current[1]))
                current = j

    def path_check(self, point):
        """Check whether the straight line to the goal is blocked.

        Args:
            point: Start of the line segment as (x, y).

        Returns:
            True if any obstacle blocks the segment, else False.
        """
        # One collision flag per obstacle.
        path_collisions = []

        for obs in self.obstacle_props:
            too_close, between = False, False

            # r_u locates the obstacle center's projection along the
            # segment; d_obs is its perpendicular distance to the line.
            r_u, d_obs = point_to_line(point, self.end, obs[0])

            # The projection falls within the segment's endpoints.
            if 0 <= r_u <= 1:
                between = True

            # The line passes within one radius of the center.
            if d_obs <= obs[1]:
                too_close = True

            # Both conditions are needed for the segment to be blocked.
            if between and too_close:
                path_collisions.append(True)
            else:
                path_collisions.append(False)

        return any(path_collisions)
    
    def gen_tree(self, max_iter=20000, callback=None):
        """Grow the tree one node at a time until the goal is visible, then trace the path.

        Args:
            max_iter: Maximum number of nodes to generate.
            callback: Optional function called with this RRT instance
                after each new node to update a live plot

        Returns:
            List of (x, y) coordinates in path_nodes

        Raises:
            RuntimeError: If the goal is not reached within max_iter
                nodes
        """
        for _ in range(max_iter):
            self.gen_node()
            if callback:
                callback(self)
            # Stop once the newest node can see the goal.
            if not self.path_check(self.nodes_list[-1][1]):
                break
        else:
            raise RuntimeError("RRT failed to reach the goal")

        # Connect the goal to the tree as its final node.
        self.gen_end_seg()
        self.nodes_list.append(["q{}".format(len(self.nodes_list)), self.end,
                                self.nodes_list[-1][0]])
        #self.find_path()
        return self.path_nodes