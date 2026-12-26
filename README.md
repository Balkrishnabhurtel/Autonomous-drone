 Grid Search or Random Sampling? Eight Path Planners
for 3-D Drone Flight over a City
Balkrishna Bhurtel
Department of Mechanical and Aerospace Engineering, Old Dominion University, Norfolk, VA, USA
Author: bbhur1@0du.edu
 
Abstract: A delivery drone that flies over a city needs a path that is short, safe and quick to compute. This work compares eight path planners for that task in three dimensions: four grid search planners (Dijkstra, A*, Weighted A* and Theta*) and four sampling-based planners (RRT, RRT*, Informed RRT* and PRM). The city is turned into an occupancy grid with 10 m cells, and every building is enlarged by a 5 m safety margin so that the drone can be treated as a point. The planners are first tested on two small toy maps, where a parameter study shows the effect of the heuristic weight, the number of neighbors, the step size, the goal bias, the number of samples and path smoothing. They are then compared on a synthetic city of 1000 m × 1000 m × 120 m and on a real building map of downtown San Francisco. The measures are success rate, path length, computing time, number of nodes, memory, total turning and clearance. Theta* gave the shortest path on both city maps, 1337.5 m and 1177.0 m, about 5 % and 3 % shorter than A*, with fewer than ten waypoints. Weighted A* expanded far fewer cells than A* (138 against 22,038 in the synthetic city) for a path at most 5 % longer. RRT was fast, but its paths were more than 30 % longer than A *'s. RRT*, Informed RRT* and PRM came within 4 to 6 % of A* in the synthetic city but were 14 to 17 % longer in San Francisco. The cell size also mattered: a 20 m grid gave a 1794 m path, while a 5 m grid gave 1375 m at a higher computing cost. For a known, static city map, any-angle grid search is therefore the most suitable choice, and sampling-based planners remain useful when the grid becomes too large.
Keywords: path planning; delivery drone; occupancy grid; A*; Theta*; RRT*; PRM________________________________________
1. Introduction
A drone that delivers medicine across a city must solve several problems at once. It must know where it is, detect obstacles, plan a route and follow that route. This paper deals with one of the problems: planning the route before takeoff. The task is called global path planning. Path planning is the first step towards autonomous navigation. Path planning means finding a collision-free route for a robot from a start to a goal [1]. Autonomous navigation consists of two components: the planner and the executor [2]. The planner determines a suitable path from start to goal, providing high-level instructions, such as where to turn and which exit to take, while the executor is responsible for following the path while reacting to unexpected events and continuously collecting the updated information about the environment.The environment is a physical space where the robot moves, known as workspace or configuration space. Configuration space represents all possible configurations of the robot. Configuration space contains two elements: the free configuration area and the obstacle configuration area [1] [2]. With the configuration space, the path planning problem becomes much closer to something that can be solved by running on a computer. 
To make a path planning problem computationally tractable, the configuration space can be discretized into a finite set of states or grid cells. Each state and cell can be represented as a vertex in the graph, with edges. The edges can be assigned weights to describe the cost of moving between states. The path planning for a drone is an active field, and several surveys classified the available methods. Two families of algorithms dominate the textbook [1] [2]. A search-based planner divides the space into cells and searches the resulting graph [1] [3] [4]. Dijkstra, A*, weighted A*, and theta*  are the best-known examples. A sampling-based planner draws random points and connects them. The rapidly-exploring random tree (RRT), RRT*, Informed RRT*, and Probabilistic roadmaps (PRM) are examples.
This paper provides both families side by side in a small and fully documented framework. Its contributions are:
•	A complete chain from building outline to waypoints, in which every planned path keeps a distance from the building.
•	Eight planners, four of each family, implemented on the same map with the same collision test and the same measuring procedure.
•	A parameter study of the eight settings on a toy problem with a narrow passage.
•	A comparison study on the two toy maps and two city maps with nine measures: efficiency and robustness and the path quality. 
•	Tested code: the collision test, the search planner and the safety are each checked against independent methods.
This paper is written so that the reader without a background in planning can follow it. Section 2 reviews the foundation, and section 3 the related works on drones. Section 4 states the problems. Section 5 describes the methods and Section 6 the experiments. Section 7 presents the results, Section 8 discusses them, and Section 9 concludes. 
2. Literature review
This section reviews the idea on which the paper is based. How a plan is formulated and represented, and how the two families of planner’s work.
2.1 Representation of the problem
Configuration space: The workspace is the physical environment in which the robot moves. It is two-dimensional for a ground robot and three-dimensional for an aerial robot. It contains the obstacles and the free area between them. The robot has a certain size, so it covers an area of the two-dimensional workspace or a volume of the three-dimensional one. For a ground robot this area is called the footprint and is often modelled as a polygon whose shape depends on the geometry of the robot.
The task of the planner is to compute a path from the current position of the robot to its destination. Along the path the whole footprint must stay in the free area, so that no part of the robot collides with the obstacle. Checking a whole shape against every obstacle is difficult. The configuration Space was introduced to simplify this problem [1], [5].
A configuration is a set of the values that fix the position of every point of the robot, and the configuration space is a set of all the configurations [1], [2]. Its dimension equals the number of degrees of freedom of the robot [5]. The configuration space does not exist physically. It is an abstract representation in which the robot is a single point without size. To make this possible, every obstacle is enlarged by the shape of the robot. The enlarged obstacle from the obstacle region C_obs and the remaining configuration form the free Space C_free [1], [2], [5]. The planning problem then becomes the search for a continuous curve in C_free that joins the start configuration and the goal configuration [1], [5].
2.2 Discretization:
The configuration space turns path planning into a search for a curve in the free space [1]. This form is closer to something a computer can solve, but one more step is needed. The configuration space is continuous, so it contains infinitely many configurations. A computer has finitely many configurations. A computer has finite memory and cannot store them all. The space must therefore be discretized, which means that it is replaced by a finite set of samples [1] [5]. The idea is the same as the sampling of a continuous signal over time, where values are kept only at fixed intervals. The sampled version is an approximation of the original. A smaller sampling interval gives a better approximation but needs more memory and more computation. A larger interval saves but loses details.
2.3 Graphs
The data structure for the discretized space is a graph. A graph consists of vertices that are joined by edges. This structure is simple and flexible. A vertex can stand for a crossing or a work station, and an edge for the path or the passage between two of them. Each edge can carry a weight that expresses the cost of using it, such as distance, time or energy. An edge can carry several costs if several properties are of interest. In path planning, the vertices are configurations and the edges are collision-free motions between them. Planning a path between two positions then becomes the search for a sequence from the start vertex to the goal vertex [1]. 
2.4 Building the graph
There are different families of methods to build the graphs like visibility graphs, Voronoi diagrams and cell decomposition [1] [3] [5]. They share one purpose but differ in their logic and in the graph they produce.
Visibility graph: The start, the goal and every corner of every obstacle become vertices. Two vertices are joined when the straight line between them touches no obstacles [5]. In a plane with polygonal obstacles, the shortest path lies on this graph [3] [1]. The methods have three limits. The path runs along the obstacles' boundaries, so the obstacles must first be enlarged by a safety margin. The size of the graph grows with the number of obstacle corners, which makes it slow in complex or changing environments. In three dimensions, the shortest path need not pass through an obstacle's corner, and finding it is NP- hard [2].
Voronoi diagram: This method has the opposite aim to that of the visibility graph. It keeps the path as far from the obstacles as possible. The graph consists of the free points that have the same distance to their two nearest obstacles [1], [6]. Its vertices are the points where three or more obstacles are equally near. This resulting path is not the shortest one, but it has the largest clearance.
Cell decomposition: The space is divided into cells. In the approximate form all cells have the same size, and each cell is marked as free or occupied [1] [3]. A cell is occupied when it contains any part of an obstacle. Every free cell becomes a vertex, and neighbouring free cells are joined by edges. The path found on this graph is the best one only up to the cell size. A smaller cell gives a more accurate result but a larger graph, which costs more memory and time.
2.5 Occupancy grid
For drone the files outdoor, the common map is a three- dimensional occupancy grid. Each cell stores the probabilities that it is occupied, so a cell can be free, occupied or unknown [3]. The model is simple, yet it holds the information a mobile robot needs most: where it can move and where it cannot. Its accuracy depends on the cell size, because a coarse grid loses small features of the environment. Octree reduces the memory need of the three- dimensional grids [7]. An occupancy grid is an approximate cell decomposition of the workspace. Enlarging its occupied cell by the size of the robot gives the configuration space on the same grid.
2.6 Searching the graph
Once the graph exists, a search algorithm finds the path. Search-based planners work on the grid graph: Dijkstra’s algorithms [8], A* [1], [3], [4], Weighted A* [2], [1] [4], Theta* [9] [1] [4]. Sampling-based planners build their own graph from random configurations: RRT [1], [3] [10], RRT* [3] [5] [4], Informed RRT* [3] [5] [4] and PRM [2] [3]. 
3. Related Work
Section 2 describes the methods; this section describes the studies that are close to this paper, and that work begins where path planning ends.
3.1 Surveys
•	Aggarwal and Kumar [3] reviews path planning for UAVS. They compared published techniques by criteria such as path length, time, energy use, robustness, and collision avoidance.
•	Yang et al. [11] They sort three-dimensional path planners into five families: sampling-based, node-based, mathematically model-based, bio-inspired, and combined methods. The eight planners of this paper belong to the first two families. 
•	Kumar et al. [4] compare the different algorithms with different spaces and maps. 
A survey compares methods through the results that their author published. Those results come from different maps, different programs and different computers. A survey can therefore say which methods exist and what they promise. It cannot say how two planners behave on the same map. That needs an experiment. 
3.2 Experimental Comparison
•	De Filippis et al. [12] plan a UAV path in three dimensions with Theta* and use A* as the reference. Their test cases contain terrains and city obstacles.
•	Kumar et al. implement nine search planners in three dimensions, among them Dijkstra’s algorithm, A*, Weight A* and D*. They test on the 13 indoor maps and measure path length, computing time, number of the path points and memory. They conclude that no planner is the best in every measure and that A*, Weighted A* and beam search suit a general 3-D environment. 
Both studies stay inside the search-based family. A random planner raises two questions that a search planner does not raise. How often does it find a path? And how much does its path change from one run to the next? 
3.3 Map for large area
This paper stores the map in a plain grid. The memory of the plain grid grows with the volume of the air space. OctoMap [7] stores an occupancy map in an octree instead. An octree is a tree of cubes. A cube is divided into eight smaller cubes only where the map needs detail, so large regions need few cubes. The plain grid is used here because it is simpler to explain and to check. 
3.4 Position of this paper
Three properties together separate this study from the work above:
•	Both families run under one protocol, with the same maps, the same collision test and the same measures.
•	Every random planner is run many times, and its success rate and the spread of its results are reported.
•	Safety is measured. For every path, the smallest distance to the original buildings is reported and compared with the required distance. 
4. Problem Formulation
Workspace and obstacles. The workspace is a box over the city.
W=[0,Lx] x [0,Ly]x[0,H]
•	Lx and Ly are the side lengths of the map.
•	H is the ceiling, the highest altitude at which the drone may fly.
Each building is a vertical prism over its outline on the ground.
Robot: The drone is modelled as a ball of radius R that can move in any direction. Its configuration is the position of its centre, q=(x,y,z). R is called the safety distance. It includes the size of the drone and a reserve for position errors.
Free Space. A configuration is allowed when the ball does not touch a building:
C_free={q in W: d(q,B)≥ R}
•	(q,B) is the distance from q to the nearest point of any building. 
Path. A path is a list of waypoints P=(p1,p2,p3,p4,…….,pn) that are joined by straight segments. The path is feasible when P0 is the start, Pn is the goal and every point of every segment lies in the free space. 
Objective. Among all the feasible paths, the planner should return one of the minimum length. 
L(P)=|p1-p0|+|p2-p1|+…..+|pn-pn-1|
•	The bar means the straight-line distance between two points.
5. Methods
All planners work on the same data structure, a three-dimensional array of the cells. The chain from the building to the waypoints has five steps. 
1.	Convert the building to an occupancy grid.
2.	As a safety layer. The result is the configuration space on the grid. 
3.	Treat the free cells as a graph, or draw random points in them.
4.	Run the planner.
5.	Convert the path from cell units to meters. There are the waypoints
5.1 From building to an occupancy grid
The workspace is divided into cubes of side r called cells. A cell is addressed by three intergers(I,j,k): I counts to the east , j counts to the north and k upwards. The number of the cells is 
N=(Lx/r) x(Ly/r)x(H/r)
A building is given by its outline on the ground and its height. A column of the cell is marked when the outline overlaps the square of that column. This is the case when the centre of the square lies inside the outline or when an edge of the outline passes through the square. The marked column is then blocked from the ground up to the roof, and the roof height is rounded up to the whole cells.The results are conservative: every cell that a building reached into is blocked. The grid never makes a building smaller. Its error is at most a whole cell.
5.2 The safety margin
The gap between two cells is the distance between the closest points of the two cubes, measured in cells. Two cells that touch have a gap of . A free cell is blocked in addition when its gap to the nearest building cell is smaller than the margin. 
m=R/r
Guarantee: let P be any point in a cell that is still free. Then P is at least R away from every building. The reason is simple. Every building lies inside building cells, and the gap between the cell of P and every building cell is at least m cells, which is R meters. 
Two consequences follow:
•	Every straight segment that crosses only free cells is safe. All eight planner build their path from such a segment, so the guarantee holds for all of them, also for the planner whose path does not follow the grid. 
•	The Gap can only take the values  0,1,1.41,1.73,2 and so on. The safety layer therefore grows in steps. Every safety distance up to the cell sizes blocks exactly one layer of cells, and the real clearance is then at least one cell size.
•	In the code, a binary dilation with a 3x3x3 block finds the cell with gap 0, and a Euclidean distance transform gives the gap of all other cells. Figure 1 shows the grid before and after these . 
fig1. Left: building heights seen from above.Middle: one layer of the occupancy grid, at the flight altitude. Black = building.Right: the same layer of the configuration space. Grey = cells added by inflate. The drone, treated as a point, may fly only in the white cells.
5.3 The grid Graph
The free cells are the vertices of a graph. An edge joins a cell to each of its 26 neighbours that is free. The cost of an edge is its length in cells:
c=square root(∆i2+∆j2+∆k2)
The three deltas are changes of the cell indices. Each one is -1,0,+1.c is 1 for straight steps, 1.41 for the diagonal steps in a plane and 1.73 for the diagonal step in space. The graph is never stored. The neighbors of a cell when the search reaches it.
5.4 Search planners
The four search planners are one function with two settings. Every reached cell n has a score.
F(n)=g(n)+w x h(n)
•	g(n) is the length of the best-known path from the start to n.
•	h(n) is the straight-line distance from n to the goal.
•	W is the weight: 0 gives Dijkstra, 1 gives A* and 2 gives Weighted A*(WA*) of this paper. 
The search keeps the reached cells in a priority queue ordered by f. It repeatedly takes the cell with the smallest f, marks it as finished and updates its neighbors. It stops when the goal is taken from the queue. The path is read by following the stored parent of each cell back to the start.
Theta* changes one step. When a neighbour n is reached from a cell c whose parent is p, the planner asks whether p can see n. If it can, n takes p as its parent, and g(n) becomes g(p) plus the straight distance from p to n. The cell c is skipped. The finished path therefore consists of a few long straight segments.
5.5 Sampling planners
RRT: The tree starts with the start point. Each iteration draws a target: the goal with a probability called the goal bias, otherwise a random point of the map. The tree node nearest to the target is extended by one step towards it. The new point is added when the segment to it is free. When the goal is within one step of a new node and visible from it, the path is complete.
RRT*: Two operations are added: a new node chooses as its parent the node within a fixed radius that gives it the shortest path from the start. Nodes within the radius are then rewired through the new nodes when this shortest their path. The planner uses all its iterations and returns the best path found.
Informed RRT*(IRRT*): Once a path of the c_best exits, the random points are drawn only from the ellipsoid.
|q-qs|+|q-qg|≤c_best
qs , qg  are the start and the goal. Points outside this region cannot lie on a shortest path.
PRM: Random points are drawn until a chosen number of them lie in free cells. Each point is joined to its K nearest point when the segment between them is free. The start and the goal are part of the roadmap, which is then searched with A*. Two simplifications keep the code short. The nearest node is found by scanning all nodes. In RRT*, the stored path costs of the nodes behind a rewind node are not updated. The final path length is always measured from the path itself, so the reported length is exact. 
6. Experimental setup
All the experiments were run with one python program that uses the libraries NumPy and SciPy.
6.1. Maps
The four maps are used; the first wall map is 30 x 30 x 15 cells with a total of 13,500 cells. A wall 2 cells thick with one window of 5 x 4 cells= 20 cells. The obstacle wall is 2 cells thick with 30 x 15 cells = 900 cells  - 2 x 20 cells = 860 cells. The second map is a box of 40 x 40 x 20 cells with a total of 3200 cells and 70 random boxes. 9.5% of the cell. Third is a synthetic city of 1000 m x 1000 m x 120 m, with 10 m cells, a total of 120000 cells, and 150 random buildings 30 to 90 m wide and 20 to 150 m tall. 21 % of the cell are blocked and 36.8 % with a safety layer. Fourth, with the San Francisco 920 m x 920 m x 120m cell of 10 m with a total of 101568 cells and 3845 boxes that describe downtown San Francisco [13], a real city. 
The toy maps have no safety layer, so that the behaviour of the planners themselves is visible. The city maps use a safety distance of R = 5 m.
On the city maps the start and the goal lie near two opposite corners at 35 m altitude. The program chooses them automatically. It takes the nearest places where a column of free cells reaches from the ground to the flight altitude and has free cells around it, so that the drone can take off and land vertically.
6.2 Setting of the parameter
Dijkstra,A*, theta*  has 26 neighbour in both city map and toy map. Weighted A* has a weight w=2. RRT has a goal biased with 5000 iterations in the Toy map and 8000 iterations in the city map. RRT* and Informed RRT with the same goal bias with 0.1 and 3000 and 4000 iterations. While PRM have 800 samples,10 neighbors and 15000 sample in city map and 12 neighbors. 
6.3 Measures
Measures are grouped by the three criteria of the comparison: effency, roboustness and the path quality. The nine measures are taken in account.
1.	Time: The criterion for time is efficiency; this is the median planning time of the run, in seconds.
2.	Nodes: The criterion for time is efficiency: this is a examined cells for a search planner, true size for RRT family , road map size for PRM. 
3.	Memory: This also comes under efficiency criterion; Peak memory of one run, measured with the trace malloc tools of the python. 
4.	Success rate: The criterion for the success rate is robustness: share of the runs that returned a path. 
5.	Spread: The criterion for the spread is Robustness: the standard deviation of the path length over the runs.
6.	Length: Sum of the length of all segments, this comes under the path quality criterion. 
7.	Turning. The criterion for the turning is path quality: sum of the angle between consecutive segments.
8.	Waypoints: The criterion for waypoints is path quality: the number of points of the path. 
9.	Clearance: The criterion for the clearance is path quality: smallest distance between the path and an original building cell, in the worst run. 
7.Results: 
7.1 Toy problems:
On the wall map the start and the goal are 23 cells apart, but every path must pass through the window, which lies far to side. On the boxes map, the start and the goal are 37 cells apart, and only a few boxes block the direct line. Below table gives the result and figure 2 shows the paths on the wall map and box map.
Wall 
Planner	Success	Length	Time	Nodes	Memory	Turning	Clerance	Waypoints
Dijkstra	100%	43.9	0.234	11924	3.23	440	0	32
A*	100%	43.9	0.087	4643	1.75	585	0	32
WA*	100%	43.9	0.065	3184	1.10	611	0	32
Theta*	100%	40.2	1.056	3943	0.92	124	0	6
RRT	100%	65.7	0.010	149	0.14	1058	0.030	24
RRT*	100%	41.9	0.806	2431	0.55	177	0.02	9
IRRT*	100%	41.4	1.097	2418	0.55	170	0.00	9
PRM	95	50.5	0.105	802	1.63	681	0.00	18

Box
Planner	Success	Length	Time	Nodes	Memory	Turning	Clerance	Waypoints
Dijkstra	100%	39.5	0.509	25079	8.11	225	0	38
A*	100%	39.5	0.019	992	0.72	450	0	38
WA*	100%	39.5	0.002	46	0.42	360	0	38
Theta*	100%	37.7	0.094	406	0.53	49	0	4
RRT	100%	52.2	0.004	49	0.14	760	0.030	19
RRT*	100%	38.6	0.570	2354	0.40	106	0.06	8
IRRT*	100%	37.5	1.274	2148	0.52	45	0.00	8
PRM	100%	44.3	0.107	802	1.55	401	0.03	13

The heuristic helps most when the direct line is nearly free: Dijkstra, A* and the WA* return the path of the same length on the both maps. On the boxes map A* examine 25 times fewer cells than Dijkstra. On the wall map the factor is only 2.6 because the straignt line guess point at the wall and not at the window.
Theta* trades time for path quality. Its path are 8.4 % shorter than the grid path on the wall map and 4.6 % shorter on the box map. The number of waypoints falls from 32 to 6 and from 38 to 4 . On the wall map the total turning falls from 585 to 124 degree. Theta* needs about ten times the time of A* on the wall map and 4 times on the boxes map. 
RRT is fast but rough: It is the fastest planner on the wall map. Its path are about 50 % longer than A* path there and their length differ by 8 cells from run to run.
RRT* and Informed RRT* reach the quality of Theta*. Their mean lengths are within 5 % of the Theta* path on both maps. On the boxes map Informed RRT* returns the shortest path of all planners, 1.4 % longer than the straight line.
A narrow passage hurts the sampling planners. PRM failed in 1 of 20 runs on the wall map and in none on the boxes map.
 
 
 Figure 2. The wall and the box map with the paths of all eight planners. Left 3D view. Right: view from above. 

7.2 Parameter study of wall map.
Parameter	Planner	Values tested	Main effect
Heuristic weight w	Grid search	0,1,1.2,1.5,2,3,4	Examined cells fall from 11,924 to 2,273. The length stays 43.93 cells up to w = 3 and is 45.19 cells at w = 5
Number of neighbors	A*,same for other, and RRT,RRT*,IRRT* not applicable. 	6,26	65.0 cells with 6 neighbours, 43.93 cells with 26
Step size
	RRT,RRT*,IRRT*, and not applicable for A*,WA*,Dijkstra	1, 2, 3, 5, 8 cells
	The tree shrinks from 328 to 54 nodes. The mean length lies between 62.9 and 69.6 cells.
Goal bias
	RRT	0, 0.05, 0.1, 0.3, 0.6
	Longest paths without bias (70.4 cells), shortest at 0.3 (62.1 cells)
Iterations
	RRT*	250, 500, 1000, 2000, 4000
	Success rises from 60 % to 100 %. The mean length falls from 46.7 to 41.6 cells.
Samples
	PRM	50,100,200,400,800,1600	Success rises from 65% to 100%. The mean length falls from 55.0 to 49.0 cells
Safety margin
	A*(gives same answer in every run)	0,1,2 cells	Length 43.93 cells, then 47.73 cells, then no path. Clearance 0, then 1.41 cells.
Shortcut smoothing
	RRT	Off, on	The mean length falls from 65.7 to 46.3 cells, and the turning from 1058 to 130 degree. 

1. Heuristic Weight: A larger weight makes searches follow the straight-line guess. It examines 81% fewer cells at w=5 than at w=0, and the path becomes only 2.9% longer. Theory allows up to times the shortest length.
2. Number of the neighbours. With 6 neighbors, the path may only run along the three axes along x, y or z, like a staircase, and is 48% longer. Diagonal moves are essential in three dimensions: 26 neighbors. As for A*, 65 cells with 6 neighbors and 43.93 cells with 26 neighbors.
3. Step size of RRT: A larger step needs fewer nodes, because everynodes covers more distance. The path becomes coarser. The tree shrinks from 328 to 54 nodes. The mean length lies between 62.9 and 69.6 cells.
4. Goal bias of RRT: Without bias the tree only wanders. A moderate bias pulls it towards the goal. A strong bias pushes it against the wall and helps no further. Longest paths without bias (70.4 cells), shortest at 0.3 (62.1 cells)
5. Iterations of RRT*:RRT* improves its tree after the first path. More iterations give a shorter path and a higher success rate, but the time grows faster than the number of iterations: 16 times more iterations cost about 60 times more time.
6. Number of samples: With few samples, the roadmap often has no connection through the window. More samples raise the success rate. The trend is not perfectly smooth, because 20 runs are a small sample. Success rises from 60 % to 100 %. The mean length falls from 46.7 to 41.6 cells.
7. Safety margin: A margin of one cell lengthens the path by 8.6% and raises its clearance from 0 to 1.41 cells. A margin of the two cells closes the window of 5x4 cells, and no path exists.
8. Shortcut smoothing. Smoothing turns the rough RRT path into one that is only 5% longer than A* path. Length 43.93 cells, then 47.73 cells, then no path.clerance 0,then 1.41 cells.
 
Figure 3. Parameter study on the wall map. (a) heuristic weight, (b) number of neighbours, (c) RRT step size, (d) RRT goal bias, (e) RRT* iterations, (f) PRM samples, (g) safety margin, (h) shortcut smoothing
 Figure 3. Parameter study on box map. (a) heuristic weight, (b) number of neighbours, (c) RRT step size, (d) RRT goal bias, (e) RRT* iterations, (f) PRM samples, (g) safety margin, (h) shortcut smoothing.
7.3 The synthetic city
The 2nd test environment is a synthetic city generated by the program. It covers 1000m x1000m of the ground, with air space to a ceiling of 120m, and is divided into cubic cell of 10m. This gives a grid of 100x100x12 cells in total. The city contains 150 box shaped building 30 to 90 m wide and 20 to 150m tall. They are placed at random with a fixed seed, so every run produced the same city.
A cell is marked as occupied when any part of the building reaches into it, which blocks 21.8 % of the cells. The drone is modelled as a sphere that must keep 5 m from every buildings. Enlarging the building by this distance gives the configuration space, in which 36.8 % of the cell are blocked.
The start lies near the south-west corner and the goal near the north-east corner, both at an altitude of 35m.The straight-line distance between them is 1301 m. All planner received the same map, start and goal. 
Planner	Success	Length	Time	Nodes	Memory	Turning	Clerance	Waypoints
Dijkstra	100%	1405.6	0.699	75,679	16.7	542	14.1	102
A*	100%	1405.6	0.270	22,038	10.8	710	14.1	102
WA*	100%	1479.8	0.003	138	1.8	1331	14.1	119
Theta*	100%	1337.5	2.461	13,599	5.9	58	11.1	8
RRT	100%	1895.3	0.020	426	0.3	2249	10.0	63
RRT*	100%	1489.3	0.281	2108	0.4	817	10.1	29
IRRT*	100%	1464.8	0.352	2,030	0.4	735	10.4	27
PRM	100%	1488.4	0.111	1502	3.6	920	10.3	30

In the synthetic city, all eight planners found a path in every run. Theta* gave the best route: it was only 2.8 % longer than the straight line and needed 8 waypoints and 58 degrees of turning, but it was the slowest planner at 2.46 s. A* and Dijkstra returned the shortest grid path of 1405.6 m, which is 8.0 % above the straight line, and A* examined about 3.4 times fewer cells than Dijkstra. Weighted A* was the fastest search planner. It examined 138 cells in about 3 ms, for a path 5.3 % longer than that of A*.
The sampling planners used the least memory but returned longer paths. RRT was 31 % longer than A* and changed most from run to run (± 133 m). RRT*, Informed RRT* and PRM were 4 to 6 % longer than A*, and Informed RRT* was the most consistent (± 25 m). Every path kept at least 10 m from the buildings, twice the required 5 m, because the grid adds a whole layer of cells around each building.
 
Figure 4. Planned paths in the synthetic city. Left: 3-D view. Right: view from above. A path that crosses a building in the view from above flies over it.
The altitude profiles in Figure 5 show why the path lengths differ. The paths of Dijkstra and A* rise step by step from 35 m to 115 m, cross the city above the roofs in a straight line, and come down again close to the goal. Theta* follows the same idea, but its path consists of two long, straight slopes instead of steps. Weighted A* behaves differently. It remains between 35 m and 75 m and passes between the buildings, and these turns make its path longer. All planners tend to climb because the cost function measures distance only. Gaining 80 m of height adds far less length than going around several buildings at low altitude.
 
Figure 5. Altitude along each path in the synthetic city. The grey blocks are the roofs under the A* path. 
7.4 Effect of cell size
The synthetic city was built again with cell sizes of 20 m and 5 m and A* was planned between the same two places. 
Cell size	Grid (cells)	Path length (m)	Cells examined	Time(s)
20 m	50x50x6=15,000	1794.1	3,689	0.03
10 m	100x100x12	1405.6	22,038	0.27
5 m 	200x200x24	1374.9	147,579	3.51

Cell blocks have more air than the building really fills, so the path with cells of 20m is 28% longer than with cells of 10m. From 10m to 5m the path improves by only 2.2%, while the examined cells grow by a factor of 6.7 and the time by factor of 13. Cells of 10m are a reasonable compromise for this city.
7.5 A real city: San Francisco
The another test environment is a model of downtown San Francisco. It is taken from the file colliders.csv of the Udacity Flying Car course repository [13]. The file describes the buildings as 3,845 boxes. Each box is given by the position of its centre towards north, east and up, and by half of its size in each of these directions, all in metres. A single box covers at most 10 m × 10 m of ground, so a large building consists of many boxes placed side by side. The tallest box reaches 212 m, and 816 boxes are taller than the flight ceiling of 120m
The boxes cover an area of 920 m × 920 m. With cubic cells of 10 m and a ceiling of 120 m, the grid has 92 × 92 × 12 cells, or 101,568 cells in total. In the occupancy grid, 25.0 % of the cells are occupied. After the buildings are enlarged by the safety distance of 5 m, 48.3 % of the cells are blocked in the configuration space. The city is therefore denser than the synthetic one, with closed building blocks and straight streets between them.
The start and the goal lie near opposite corners of the map at an altitude of 35 m, with a straight-line distance of 1168 m between them. All eight planners were run on this map with the same settings as in the synthetic city.
Planner	Success	length	Time	Nodes	Memory	Turning	Clearance	Waypoints
Dijkstra	100%	1210.7	0.555	50987	14.6	315	14.1	91
A*	100%	1210.7	0.042	4743	3.3	1170	14.1	91
WA*	100%	1210.7	0.002	91	1.5	675	14.1	91
Theta*	100%	1177.0	0.162	2022	2.3	33	14.1	9
RRT	100%	1640	0.018	176	0.2	1998	10.1	56
RRT*	100%	1387.8	0.160	1151	0.3	598	10.5	27
IRRT*	100%	1382.1	0.255	1129	0.2	592	10.6	27
PRM	100%	1418.8	0.107	1502	3.5	1004	10.0	32

In the real-map experiment, the grid-based planners(Dijkstra, A*, Weighted A* and theta*) all located the same open corridor, a wide gap between the building blocks that run diagonally across the map, and flew it at a constant altitude of 35m. Their paths were 3.6% longer than the straight line between start and goal, while the Theta* path exceeded it by only 0.7%. The map also suited heuristic guidance well: A* expanded just 91 cells, the same as the number of cells on its own path, and still returned a path as long as the one from A*.
The sampling-based planner did not find this corridor. Their typical path climbed to between 80 to 120 m and passed over the building blocks instead of between them. As a result, they were 14 to 14% longer than the A* path, and the RRT paths were 36% longer. RRT* and Informed RRT* also varied more in path length from run to run than they did in the synthetic city.
 Figure 6. Planned paths in San Francisco. Left:3D view, right: view from above. Figure 7. Altitude along each path in San Francisco. The search stays at 35m. 
Figure 7 shows the altitude of the drone along each planned path. The horizontal axis gives the distance flown, and the vertical axis gives the altitude. All paths begin and end at 35 m, the altitude of the start and the goal. The four search planners, Dijkstra, A*, Weighted A* and Theta*, stay at 35 m for the whole flight, so their curves fall on one flat line. They use an open corridor that crosses the map diagonally between the building blocks. The roofs under this corridor are only 10 m to 20 m high, which leaves a gap of at least 15 m below the drone. These are the shortest paths in the figure: the Theta* path ends at 1177 m and the grid paths at 1211 m, against a straight-line distance of 1168 m.
The four sampling planners behave differently. RRT*, Informed RRT* and PRM climb to between 105 m and 120 m early in the flight, cross the building blocks from above, and descend in several steps towards the goal. RRT remains lower, below 80 m, but it wanders most and produces the longest path of about 1650 m. The reason for this difference is the way the two families explore the space. A search planner examines neighbouring cells one by one and therefore finds the corridor. A sampling planner tests random points, and few of them fall inside a narrow corridor, while the open air above the roofs is large and easy to reach. The extra climbing and descending explain why the sampling planners return paths that are 14 % to 36 % longer than the A* path. For each sampling planner the figure shows the run with the median length, so another run would differ in detail but follow the same pattern.
8. Discussion: 
Choice of planner family: For the three-dimensional map, the search-based planners performed better in this study. Theta* produced the shortest route with fewer turns in both cities, and each search planner gave identical results every time it was run. The sampling-based planner were also successful in all the runs, yet their routes were longer and differed from one random seed to the next. On the San Francisco map none of them made use of the open corridor between the building blocks. The reason lies in the size of the problem. When only the position of the drone is planned, the space has three dimensions and a grid can cover it completely. Sampling-based planners were developed for spaces of much higher dimension, in which a grid cannot be built. 
Influence of the parameters: Each planner offers one setting that trades computing time against path quality. For the grid search this is the heuristic weight, for RRT*the number of iterations, and for PRM the number of samples. The map settings had a stronger effect than any of these. The cell size and the safety distance determine whether a path can be found at all.  
Three practices were needed to compare the planners fairly. First, every planner used the same map, the same collision test and the same measures. Second, each random planner was run several times, and the spread was reported next to the mean. Third, the clearance was measured against the original obstacles and not against the enlarged ones without these practices; two results would have gone unnoticed. In San Francisco, grid paths of equal length had very different total turning,15 degrees against 1170 degrees. In the synthetic city, the length of the RRT path changed by 7% from run to run, so a single run says little about this planner.  
8.1 Practical  Guidance:
The results suggest a different planner for each of five situations. When the route is computed once before take-off, and its quality is the main concern, Theta* is the best choice, because it gave the shortest route with the fewest turns in both cities. When an answer is required within a few milliseconds, Weighted A* is preferable. In the synthetic city it examined only 138 cells, whereas A* examined 22,038, and its path was 5.3 % longer. In San Francisco its path was as short as the A* path. When the shortest path on the grid must be guaranteed, A* should be used. It is optimal on the grid and examined 3.4 times fewer cells than Dijkstra in the synthetic city. When very little memory is available, RRT followed by shortcut smoothing is a reasonable option, since it stores only its tree, and smoothing removed most of the detours on the wall map. 
8.2 Limitation:
•	Each map was tested with one start and one goal. Other pairs could change the ranking of the planner. 
•	The map is static and completely known; trees, cable, cranes and other aircraft are missing, and the San Francisco map describes the building only as boxes.
•	The drone is a ball that can turn on the spot. Speed, acceleration and tuning limit are ignored.
•	The cost is distance only. Climbing costs, Energy cost, risk cost, weather cost, Population cost and regulation cost nothing extra, so the planned routes fly higher than a real drone would choose. 
•	The sampling planner was run with one set of settings on the city maps. More iterations would probably improve RRT* and Informed RRT*. 
•	The program is plain Python and was timed on one computer. The times show the order of the planners, not absolute limits.
9. Conclusion and future works
Eight path planners were compared on the same three-dimensional map with the same collision test and the same measures. The occupancy grid with a safety layer gave all of them a guaranteed distance from the buildings. For the route of a delivery drone across a known city, the any-angle search planner Theta* gave the best result on all maps. Its routes were 2.8% and 0.7 % longer than the straight line and had at most 9 waypoints. Weighted A* was the fastest search planner and answered within a few milliseconds. The sampling planners RRT, RRT*, Informed RRT* and PRM returned longer paths from run to run. The cell size and the safety distance prove to be as important as the choice of the planner, because they decide whether a path exists at all.  
Five steps would bring the work close to a real delivery drone: 
1.	A cost with the term for climbing, energy, risk, population and run a machine learning model. 
2.	A trajectory with a limit on speed and acceleration, built on the planned path.
3.	Octree map, to cover a larger area and to a small cell only near buildings.
4.	Works can be done is higher dimension.
5.	Map of the real operating area, more pairs of start and goal, and flight test in a simulator. 














References

[1] 	S. M. LaValle, Planning Algorithms, Cambridge: Cambridge University Press, 2006. 
[2] 	H. Choset, K. M. Lynch, S. Hutchinson, G. Kantor, W. Burgard, L. E. Kavraki and S. Thrun, Principles of Robot Motion: Theory, Algorithms, and Implementations, Cambridge, MA: MIT Press, 2005. 
[3] 	S. N. Aggarwal, "Path planning techniques for unmanned aerial vehicles: A review, solutions, and challenges," Computer Communications, vol. 149, p. 270–299, 2020. 
[4] 	P. Kumar, K. Pal, P. Kumar, M. C. Govil, D. S. Rajpoot and A. Vidyarthi, "Heuristic Path-Planning Techniques in Indoor Complex Three Dimensional Environment for Unmanned Aerial Vehicles," Transactions on Emerging Telecommunications Technologies, vol. 37, no. 1, p. e70319, 2026. 
[5] 	K. M. L. a. F. C. Park, "Modern Robotics: Mechanics, Planning, and Control," Cambridge, U.K, Cambridge Univ. Press, 2017, p. ch 2.
[6] 	J. J. Canny, "New lower bound techniques for robot motion planning problems," in Proceedings of the 28th Annual Symposium on Foundations of Computer Science (FOCS), Los Angeles, CA, USA, 1987. 
[7] 	A. K. M. M. C. W. Hornung, "OctoMap: An efficient probabilistic 3D mapping framework based on octrees," Autonomous Robots, vol. 34, no. 3, p. 189–206, 2013. 
[8] 	E. W. Dijkstra, "A note on two problems in connexion with graphs," Numerische Mathematik, vol. 1, pp. 269-271, 1959. 
[9] 	K. Daniel, A. Nash, S. Koenig and A. Felner, "Theta*: Any-angle path planning on grids," Journal of Artificial Intelligence Research, vol. 39, pp. 533-579, 210. 
[10] 	S. M. LaValle, "Rapidly-exploring random trees: A new tool for path planning," Ames, IA, 1998.
[11] 	J. Q. D. S. J. X. J. H. a. Y. X. L. Yang, "Survey of robot 3D path planning algorithms," J. Control Sci. Eng, 2016. 
[12] 	G. G. a. F. Q. L. De Filippis, ""Path planning strategies for UAVS in 3D environments," Journal of Intelligent & Robotic Systems, vol. 65, no. 1-4, pp. 247-264, 2012. 
[13] 	Udacity, "FCND-Motion-Planning," Udacity, [Online]. Available: https://github.com/udacity/FCND-Motion-Planning?utm_source=chatgpt.com. [Accessed November 2026].
[14] 	P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," IEEE Transactions on Systems Science and Cybernetics, vol. 4, no. 2, pp. 100-107, 1968. 
[15] 	T. M. A. Lozano-Pérez, "An algorithm for planning collision-free paths among polyhedral obstacles," Communications of the ACM, vol. 22, no. 10, pp. 560-570, 1979. 



Appendix A. Simulation code, data files and how to reproduce the results 
Table B1. Simulation code.
File 	Content 
maps.py 	The 	map sources (synthetic_city, colliders_city, osm_city), the conversion of outlines to cells (footprints_to_grid), the configuration space (inflate) and the choice of start and goal (nearest_pad) 
planners.py 	The eight planners, the collision check and the path measurements 
common.py 	evaluate, which runs a planner and measures it; the tables and the figures 
run_phase2.py 	The experiment script of this report 
3_phase2_experiments.ipynb 	The same experiment as a Jupyter notebook 
self_test.py 	Independent checks of the code 

Table B2. Data files in the folder out. Each name starts with p2_synthetic or p2_colliders.

File ending 	Content 	Used for 
_grid.npz 	The occupancy grid and the configuration space as arrays, with the cell size, the start cell and the goal cell 	Figure 1 
_table.csv 	The measurements of all planners 	Table 3, 
_waypoints.csv 	The waypoints of every planner: x, y and altitude in metres 	Appendix B 
_resolution.csv 	The cell-size study 	Table 4, Table A2 
_map.png, 
_paths.png, _profile.png 	The figures 	Figures 1, 2, 3, A1, A2 
colliders.csv (in the main folder) 	The San Francisco building data [14] 	San Francisco map 

Steps to reproduce every number: 
6.Install Python 3.10 or newer, then the libraries: pip install numpy scipy matplotlib 	notebook. 
7.Run python self_test.py. It must end with ALL TESTS PASSED. 
8.Run python run_phase2.py, or run all cells of 3_phase2_experiments.ipynb. This gives the 	results for the synthetic city in 1 to 2 minutes. 
9.In the settings at the top, change MAP = "synthetic" to MAP = "colliders" and run again. 	This gives the results for San Francisco. 
The sampling planners use fixed random seeds (0 to 9), so path lengths, success rates and node counts repeat from run to run. Times and memory depend on the computer. 
Appendix B. Waypoints of the Theta* routes 
Tables B1 and B2 list the waypoints that a flight controller would receive. x points east and y points north, in the coordinates of each map. 
Table B1. Theta* route in the synthetic city (1337.5 m).
Waypoint 	x (m) 	y (m) 	Altitude (m) 
0 (start) 	35 	55 	35 
1 	95 	105 	55 
2 	275 	245 	115 
3 	365 	325 	105 
4 	815 	695 	55 
5 	905 	775 	45 
6 	915 	785 	45 
7 (goal) 	975 	955 	35 

Table B2. Theta* route in San Francisco (1177.0 m). The whole route is at 35 m altitude.
Waypoint 	x (m) 	y (m) 
0 (start) 	-329.2 	-310.2 
1 	-269.2 	-260.2 
2 	-149.2 	-150.2 
3 	-19.2 	-20.2 
4 	40.8 	49.8 
5 	70.8 	79.8 
6 	180.8 	179.8 
7 	280.8 	279.8 
8 (goal) 	450.8 	559.8 
Appendix C. Glossary 
Term 	Meaning 
Global planner 	A planner that uses the whole map before the flight and returns a complete route 
Workspace 	The physical space in which the drone moves: here a box over the city 
Configuration 	Everything needed to say where the robot is. For a ball-shaped drone it is the position (x, y, z) 
Configuration space 	The set of all configurations. Here: the map in which every building is grown by the safety distance, so that the drone can be planned as a point 
Occupancy grid 	An array that stores for every cell whether it is free (0) or blocked (1) 
Cell size r 	The side of one cell in metres. Also called the resolution 
Ceiling 	The highest altitude at which the drone may fly. It is the top of the grid 
Safety distance R 	The smallest distance that the drone must keep from any building 
Safety layer 	The free cells that are blocked in addition, to enforce the safety distance 
Clearance 	The smallest distance between a finished path and a building 
State 	One situation of the robot that the planner can reason about. Here: a cell or a point 
Action 	A change from one state to another. Here: a step to a neighbour cell, or a straight move 
Constraint 	A condition that every state or action must satisfy. Here: no blocked cell may be entered 
Cost 	The quantity that the planner minimises. Here: the path length 
Heuristic 	A quick guess of the remaining cost to the goal. Here: the straight-line distance 
Search planner 	A planner that searches the grid cell by cell: Dijkstra, A*, Weighted A*, Theta* 
Sampling planner 	A planner that builds its own graph from random points: RRT, RRT*, Informed RRT*, PRM 
Node 	One element of the planner's graph: an examined cell, a tree point or a roadmap point 
Line of sight 	Two points have line of sight when the straight line between them crosses no blocked cell 
Waypoint 	One point of the final route that the drone must fly through 
Path and trajectory 	A path is a list of points without time. A trajectory also says when the drone is at each point 
Total turning 	The sum of all changes of direction along a path, in degrees 
Success rate 	The share of runs in which a planner found a path 
Standard deviation 	A measure of how much repeated runs differ from their mean 
Geometric simulation 	A simulation of shapes and paths only, without forces and motion of the vehicle 

