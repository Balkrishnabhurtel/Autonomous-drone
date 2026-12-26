REVISED HW4 - RRT for a 30 x 10 rectangular robot

classic_RRT_w_edges.m : main function. Run this file in MATLAB.
world_col.m           : collision detection for the revised map.
collision.m           : separating axis test, used by world_col.m.
plot_tree.m           : draws the revised map and the robot.

How to run: put the four .m files in one folder, open classic_RRT_w_edges.m in MATLAB, press Run.

Changes compared with the original code:
1. Start Qi = [165 40 90], goal Qg = [40 160 0]              (classic_RRT_w_edges.m)
2. Obstacle rectangles of the revised map                     (world_col.m and plot_tree.m)
3. Collision checks along an edge: one every 2 units / 3 degrees instead of 10 per edge
4. Clear goal test with isequal                               (classic_RRT_w_edges.m)
5. One line corrected in collision.m (c3 used x and y the wrong way round)
