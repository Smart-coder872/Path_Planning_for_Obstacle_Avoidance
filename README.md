# Path Planning for Obstacle Aviodance
This code can be executed by running simulator.py.

# Implementation
## Helper Functions.py**
This was mainly to improve the code more readablility and modularity by letting both path planning algorithms share the same functions. Unfortunately, I did not have time to fully implement this. In retrospect, I would probably have finished both planners first and then moved their shared functions into a helper file, which would have made combining them easier. The functions I did separate from RRTStar are below:
- **calc_distance()**: Computes the distance between to points to later calculate closest node to goal and check for obstacle collisions
- **point_to_line** Connects the dots; estimates a line between two points

## DStarLite.py**
This implementation is based off of the pseudocode from this paper (https://cdn.aaai.org/AAAI/2002/AAAI02-072.pdf). Below is a picture of the pseudocode:

![Pseudocode from DStarLite Paper](dstarmath.png)
### Variables
- **self.side_len**: Number of cells along each side of the square grid
- **self.s_start**: The robot's current cell as (x, y); begins at the start and updates as the robot moves
- **self.s_goal**: The goal cell as (x, y); stays fixed and is where the search begins
- **self.S**: List of every vertex in the grid 

- **self.straight**: Cost of a horizontal or vertical move
- **self.diag**: Cost of a diagonal move

- **self.g**: Each cell's current estimated cost to the goal; all start at infinity
- **self.rhs**: One-step lookahead costs, based on the best neighbor's g plus the cost to move there
- **self.U**: Priority queue of cells whose g and rhs disagree, stored as ((k1, k2), cell) with the lowest key processed first
- **self.k_m**: Running offset that grows by the heuristic distance the robot has moved between map changes, so older queue entries don't all need new keys
### Functions
- **neighbors()**: Finds the grid cells (up to 8) surrounding a given cell
- **h()**: This is the distance heuristic function based on this source (https://theory.stanford.edu/~amitp/GameProgramming/Heuristics.html); estimates the octile distance between two cells to focus the search
- **c()**: Determines the cost of moving between two adjacent cells; calculates a separate cost for moving straight, moving diagonally, or blocked (infinite)
- **pred()** and **succ()**: Uses **neighbors()**; Returns the cells that follow or preceed a specified cell (identical here since moves work both ways)
- **calculate_key()**: Uses **h()**; Gives a cell its two-part priority in the queue, lowest first
- **initialize()**: Uses **h()**; Sets the goal's cost to 0 and adds it to the queue, so the search runs from goal to start
- **update_vertex()**: Uses **find()** and **calculate_key()**; Adds, updates, or removes a queued cell depending on whether its two cost estimates (g and rhs) agree
- **compute_shortest_path()**: Uses **calculate_key()** and **update_vertex()**; Processes queued cells until the cost from the robot's current cell is settled
- **update_edge_cost()**: Uses **neighbors()**; Acts as the robot's sensor, checking the 8 surrounding cells and reporting newly blocked moves
- **main()**: Uses **update_edge_cost()**, **initialize()**, **compute_shortest_path()**, and **update_vertex()**; Moves the robot one cell at a time toward the goal and replans when it finds a new obstacle

### Additions
- **neighbors()**: The pseudocode assumes each cell's neighbors are already known. This function generates them for an 8-connected grid.

## RRT.py**
This implementation is adapted from this repo (https://github.com/comprobo25/recitation_examples/blob/main/path_planning/rrt-star.ipynb) from the CompRobo 2025 recitation materials. 
### Variables
- **self.side_len**: Number of cells along each side of the square grid
- **self.num_obs**: Number of obstacles
- **self.obstacle_props**: List of obstacles, each as [center, radius]
- **self.start**: Starting position
- **self.end**: Goal position

- **self.nodes_list**: Every node in the tree as [name, (x, y), parent_name]; begins with only the start node
- **self.segments_list**: Every branch of the tree as [parent point, child point], used to draw the tree
- **self.path_nodes**: Points along the final path, ordered from start to goal
- **self.path_segments**: Branches that make up the final path, each as (from point, to point)
### Functions
- **find_closest()**: Figures out which node is closest to the goal
- **obstacle_check()**: Determines if a specified point collides with an obstacle
- **path_check()**: Determines if a specified node collides with an obstacle
- **gen_node()**: Uses **obstacle_check()** and **find_closest()**; Extends the tree from the node result after running **find_closest()** and if **obstacle_check()** finds no obstacles
- **gen_end_seg()**: Appends the node connecting the closest point to the goal
- **find_path()**: Essentially is connecting the dots; traces the tree branch that completely connects to the start point and finish point

- **gen_tree()**: Uses **path_check()**, **gen_node()**, **gen_end_seg()**, and **find_path()**; Outputs each branch one at a time for visual intrepretation

### Additions
- **gen_tree()**: This function has been updated from the original to include a feature to plot each banch one at a time rather than all at once. This is to ensure the plot can easily be visually followed and debugged if needed. This also helps visually demonstrate the concept.

## Simulator.py
This code is mostly also adapted from this repo (https://github.com/comprobo25/recitation_examples/blob/main/path_planning/rrt-star.ipynb). This file runs RRT and D* Lite on the same random world, one after the other, and plots them side by side.

### Environment Class
Builds the shared world so both planners solve the same problem.

- **__init__()**: Uses **gen_obstacles()**, **gen_start_end()**, and **circles_to_cells()**; Creates a random world with 15 to 25 obstacles
- **gen_obstacles()**: Creates random circular obstacles that don't overlap
- **obstacle_check()**: Determines if a point is inside or touching an obstacle
- **gen_start_end()**: Uses **obstacle_check()**; Picks a free start in the lower left and a free goal in the upper right
- **circles_to_cells()**: Converts the circles into blocked grid cells for D* Lite, padded by cell_margin
- **cell()**: Rounds a point to the nearest grid cell, keeping it within bounds

### PlanningSimulator Class
Runs both planners and handles the live plots.

- **__init__()**: Uses **cell()** and **init_plot()**; Sets up RRT, the D* Lite start and goal cells, and the figure
- **draw_world()**: Draws the obstacles, start, and goal on one panel
- **init_plot()**: Uses **draw_world()**; Creates the two panels and the lines and points updated during each run
- **pause()**: Pauses briefly so the plot can redraw when live is on
- **on_tree_node()**: Uses **pause()**; Redraws the RRT tree every draw_every nodes
- **on_dstar_step()**: Uses **pause()**; Updates the robot, its trail, and the discovered obstacle cells
- **run_rrt()**: Uses **gen_tree()** with **on_tree_node()**; Grows the tree and draws the final path
- **run_dstar()**: Uses **DStarLite.main()** with **on_dstar_step()**; Frees the start and goal cells, then plans and draws the path
- **run()**: Uses **run_rrt()** and **run_dstar()**; Runs both planners in order
- **plot()**: Optionally saves the figure, then keeps the window open

### Additions
- **Live plotting**: The tree is drawn while it's being built, through a callback from both path planners
- **D* Lite panel**: A side-by-side view shows the robot, its path and the obstacle cells it discovers
- **Shared environment**: The environment class creates the obstacles, start and goal so both planners use the same world

# Tests
Most of my testing had been based off of whether or not my code would run and fixing bugs as I encountered them. I decided to do the testing this way to both ensure I was on track with my timeline and to focus on what specifically needed testing as bugs appeared. However, my preferred method is to think of tests as I write the code. The main drawback is that this takes a substantial amount of time and there are seemingly infinite elements to test. If I were to have an optimal approach going forward, I would probably combine coming up with tests ahead of time with testing after the code runs successfully to be time efficient while also being confident that my code runs reliably.

The testing is a work in progress and there are a couple conditions that I need to verify before I can consider this code reliable. Mainly, when the DStar Lite algorithm plots, it graphs as a straight line and then diagonal when unobstructed. This is unexpected because the graph is supposed to be plotting directly between the start and end point and readjusting when detecting an obstacle. 

Because rrtstar was adapted from a direct implementation, I had made the assumption that this code had already been tested and deprioritized testing it myself. However, before I can call this code reliable, I plan to test it. 

The tests that I ran are in a **scratch_paper.py** file located in a folder called "test". The tests in the "scratch paper" file have mostly been to print and the output of specific functions and understand the output structure. 