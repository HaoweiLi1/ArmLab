"""Print the two coordinate arrays for the 50 mm workspace grid."""

import numpy as np

grid_x_points = np.arange(-450, 500, 50)
grid_y_points = np.arange(-175, 525, 50)
grid_points = np.array(np.meshgrid(grid_x_points, grid_y_points))

for i in grid_points:
    print(i)
    print("i-th element")
