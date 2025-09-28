#The below import are all that should be used in this assignment. Additional libraries are not allowed.
import numpy as np 
import math 
from scipy.sparse.csgraph import dijkstra
from scipy.sparse.csgraph import shortest_path
import matplotlib.pyplot as plt 
import random 
import argparse
import collections
import sys
import csv

'''
==============================
The code below here is for your occupancy grid solution
==============================
'''

# change filename to change file

filename = 'map1.csv'



def read_map_from_file(filename):
    '''
    This functions reads a csv file describing a map and returns the map data
    Inputs:
        - filename (string): name of the file to read
    Outputs:
        - map (tuple): A map is a tuple of the form (grid_size, start_pos, goal_pos, [obstacles])
            grid_size is an tuple (length, height) representing the size of the map
            start_pos is a tuple (x, y) representing the x,y coordinates of the start position
            goal_pos is a tuple (x, y) representing the x,y coordinate of the goal position
            obstacles is a list of tuples. Each tuple represents a single  circular obstacle and is of the form (x, y, radius).
                x is an integer representing the x coordinate of the obstacle
                y is an integer representing the y coordinate of the obstacle
                radius is an integer representing the radius of the obstacle
    '''

    #Your code goes here
    with open(filename, 'r', newline ='') as file:
        old_data = csv.reader(file)

        data = [[int(value) for value in row]for row in list(old_data)] # converts into list of lists
        grid_size = tuple(data[0])
        start_pos = tuple(data[1])
        goal_pos = tuple(data[2])
        obstacles = [tuple(row) for row in data[3:]]
        map = (grid_size, start_pos, goal_pos, obstacles)


        return map # returns a tuple of the tuples
# define our constants


read_map_from_file(filename)
cell_size = 5
map_data = read_map_from_file(filename)
grid_size, start_pos, goal_pos, obstacles = map_data


def divide_map_into_cells(grid_size, cell_size):
    """
    gets a list of all the cell centers in the map in tuples of (x, y) coordinates
    """
    half_size = cell_size/2
    num_of_cells_across = int(grid_size[0]/cell_size)
    center_of_cells = []
    for row in range(num_of_cells_across):
        y_center = (row*cell_size) + half_size
        x_center = []
        for column in range(num_of_cells_across):
            x_center = (column*cell_size) + half_size
            center_of_cells.append((x_center, y_center))
    return center_of_cells
            
       
def is_cell_occupied(cell_center, obstacles, cell_size): 
    x_center, y_center = cell_center
    half_size = cell_size/2
    min_x, max_x = x_center - half_size, x_center + half_size
    min_y, max_y = y_center - half_size, y_center + half_size

    for obstacle in obstacles: # repeat each obstacle for every single cell in the grid
            x_obstacle, y_obstacle, radius = obstacle
            
            #Case 1 if the center of the circle is inside the rectangle
            #e.g. if the circle radius is not large enough to erach boundaries of the cell
            if min_x < x_obstacle < max_x and min_y < y_obstacle < max_y:
                return True
            #Case 2 if the coners of the cell are inside the circle
            #e.g. if the circle engulfs the whole cell with no intersection of the circumferance and cell boundary
            
            
            corners = [(min_x, min_y), (min_x, max_y), (max_x, min_y), (max_x, max_y)]
            # calculate distamce to center of circle from corners, if less than the radius of the circle then is inside the circle
            for corner in corners:
                    x_corner, y_corner = corner
                    distance = math.sqrt((x_corner-x_obstacle)**2+(y_corner-y_obstacle)**2)
                    if distance < radius:
                        return True



            #Case 3 if the circumference ' dips ' into the cell
            if (radius**2-(min_x - x_obstacle)**2) > 0:
                if  min_y<(math.sqrt(radius**2-(min_x - x_obstacle)**2)+y_obstacle)<max_y: 
                # checking if the circumference of the circle hits the cell's boundary
        
                    if ((4*(y_obstacle**2))-4*((y_obstacle**2)-(radius**2)+((min_x-x_obstacle)**2)))>0:
                        return True
                # if the determinant of the intersection is more than 0 this means the circle intersects this twice and the circle infiltrates the cell
                
            #repeated for the 4 boundary lines of the cell
            if (radius**2-(max_x - x_obstacle)**2)>0:
                if  min_y<(math.sqrt(radius**2-(max_x - x_obstacle)**2)+y_obstacle)<max_y:
                    if ((4*(y_obstacle**2))-4*((y_obstacle**2)-(radius**2)+((max_x-x_obstacle)**2)))>0:
                        return True
                
            if(radius**2-(min_y - x_obstacle)**2) > 0:
                if  min_x<(math.sqrt(radius**2-(min_y - x_obstacle)**2)+y_obstacle)<max_x:
                    if ((4*(x_obstacle**2))-4*((x_obstacle**2)-(radius**2)+((min_y-y_obstacle)**2)))>0:
                        return True
                
            if (radius**2-(min_x - x_obstacle)**2) > 0 :
                if  min_x<(math.sqrt(radius**2-(min_x - x_obstacle)**2)+y_obstacle)<max_x:
                    if ((4*(x_obstacle**2))-4*((x_obstacle**2)-(radius**2)+((max_y-y_obstacle)**2)))>0:
                        return True
    return False
        


 

def make_occupancy_grid_from_map(map_data, cell_size):
    '''
    This function takes a map and a cell size (the physical size of one "cell" in the grid) and returns a 2D numpy array, 
    with each cell containing a '1' if it is occupied and '0' if it is empty
    Inputs: map (tuple) - see read_map_from_file for description.
    Outputs: occupancy_grid - 2D numpy array
    '''
    #Your code goes here
    grid_size, start_pos, goal_pos, obstacles = map_data

    cell_centers = divide_map_into_cells(grid_size, cell_size) # uses previous function

    grid_length = int(grid_size[0]/cell_size)           # gets new grid size in according to cell length
    occupancy_grid = np.zeros((grid_length, grid_length), dtype=int)    #creates a blank array of 0's


    for i, cell_center in enumerate(cell_centers):  # i iterates over the cell_centers coordinates found earlier in the divide_map_into_cells function
        x_center, y_center = cell_center
        row = int(y_center / cell_size)
        column = int(x_center / cell_size)

        if is_cell_occupied(cell_center, obstacles, cell_size):
            occupancy_grid[row][column] = 1
    return occupancy_grid

map_data = read_map_from_file(filename) 
grid_size, start_pos, goal_pos, obstacles = map_data
print('dimension is', grid_size, 'start postition is', start_pos, 'goal position is', goal_pos, 'obstacles are', obstacles)
occupancy_grid = make_occupancy_grid_from_map(map_data, cell_size)
print(make_occupancy_grid_from_map(map_data, cell_size))


def make_adjacency_matrix_from_occupancy_grid(occupancy_grid):
    '''
    This function converts an occupancy grid into an adjacency matrix. We assume that cells are connected to their neighbours unless the neighbour is occupied. 
    We also assume that the cost of moving from a cell to a neighbour is always '1' and allow only horizontal and vertical connections (i.e. no diagonals allowed).
    Inputs: occupancy_grid - a 2D (NxN) numpy array. An element with value '1' is occupied, while those with value '0' are empty.
    Outputs: A 2D (MxM where M=NxN) array. Element (i,j) contains the cost of travelling from node i to node j in the occupancy grid. 
    '''

    #Your code goes here
    N = occupancy_grid.shape[0]
    M = N**2 # shape of the adjacency grid
    adjacency_matrix = np.zeros((M,M), dtype=int)
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    for adj_row in range(N):
        for adj_column in range(N):
            if occupancy_grid[adj_row][adj_column] == 1:
                continue
            node = adj_row * N + adj_column
            for row, col in directions:
                new_row, new_col = row + adj_row,  col + adj_column
                if 0 <= new_row < N and 0 <= new_col < N and occupancy_grid[new_row][new_col] == 0:
                    neighbour = new_row * N + new_col
                    adjacency_matrix[node][neighbour] = 1
    return adjacency_matrix

adjacency_matrix = make_adjacency_matrix_from_occupancy_grid(occupancy_grid)

def get_predecessors_grid(adjacency_matrix):
    dist_matrix, predecessors = shortest_path(adjacency_matrix,method = 'D', return_predecessors = True)
    return predecessors

predecessors = get_predecessors_grid(adjacency_matrix)

def get_path_from_predecessors(predecessors, map_data, cell_size):
    '''
    This function takes a predecessors matrix, map_data and cell_size as input and returns the path from start to goal position. 
    We take the mid-point of each cell as the (x, y) coordinate for the path.
    Inputs: predecessors - a 2D numpy array (size = M = NxN, where N is the length of an occupancy grid) produced by scipy's implementation of Dijkstra's algorithm.
            Each element i tells us the index of the node we should travel to if we are in node j. 
            map_data -  (tuple) see read_map_from_file for description.
            cell_size - (integer) the physical size corresponding to a single cell in the grid.
    Outputs: path - A list of tuples (x, y), where (x, y) are the coordinates of a position we can travel to in the map. 
    '''

    #Your code goes here
    grid_size, start_pos, goal_pos, obstacles = map_data
    N = grid_size[0]// cell_size
    cell_centers = divide_map_into_cells(grid_size, cell_size)


    start_x = start_pos[0]//cell_size   
    start_y = start_pos[1]//cell_size
    goal_x = goal_pos[0]//cell_size
    goal_y = goal_pos[1]//cell_size
    
    start_index = int(start_y * N + start_x) - 1
    goal_index = int(goal_y * N + goal_x)  
    
    path = []
    current_index = goal_index 
    while current_index != start_index - 1:
        # Convert index to (row, column)

        current_row = current_index // N
        current_col = current_index % N
        H = current_col 
        K = current_row 
        
        current_index = predecessors[start_index][current_index]                 

        if current_index < 0:
            break
        
        path.append(cell_centers[(H * N) + K])
    path.append((cell_centers[((start_x//cell_size)*N) + start_y//cell_size]))

     
    return path[::-1]  

def constants():
    map_data = read_map_from_file(filename)

    occupancy_grid = make_occupancy_grid_from_map(map_data, cell_size)
    adjacency_matrix = make_adjacency_matrix_from_occupancy_grid(occupancy_grid)
    print('Current map is', filename)
    print("Adjacency matrix for", filename)
    print(adjacency_matrix)

    predecessors = get_predecessors_grid(adjacency_matrix)
    print("Predecessors matrix for", filename)
    print(predecessors)

    path = get_path_from_predecessors(predecessors, map_data, cell_size)
    if len(path) > 3:
        print("Final path for", filename,'is', path)
constants()


def plot_map(ax, map_data):
    '''
    This function plots a map given a description of the map
    Inputs:
    ax (matplotlib axis) - the axis the map should be drawn on
    map_data - a tuple describing the map. See definition in read_map_from_file function for details.
    '''
    if map_data:
        start_pos = map_data[1]
        goal_pos = map_data[2]
        obstacles = map_data[3]

        ax.plot(goal_pos[0], goal_pos[1], 'r*')
        ax.plot(start_pos[0], start_pos[1], 'b*')

        for obstacle in obstacles:
            #Obstacle[0] is x position, [1] is y position and [2] is radius
            c_patch = plt.Circle((obstacle[0], obstacle[1]), obstacle[2], color='red')
            ax.add_patch(c_patch)
    else:
        print("No map data provided- have you implemented read_map_from_file?")

def plot_path(ax, path):
    '''
    This function plots the path found by your occupancy grid solution.
    Inputs: 
        ax (matplotlib axis) - the axis object where the path will be drawn
        path (list of tuples) - a list of points (x, y) representing the spatial coordinates of a path.
    '''
    x_points = []
    y_points = []
    for point in path:
        path_x, path_y = point
        x_points.append(path_x)
        y_points.append(path_y)

    ax.plot(y_points, x_points, 'g-', label='Path to goal')  
    ax.plot(y_points, x_points, 'go', label='points')  
    ax.legend()
path = get_path_from_predecessors(predecessors, map_data, cell_size)

fig, ax = plt.subplots()
plot_map(ax, map_data)
if len(path) < 3:
    print('No path found in:', filename)
elif len(path) > 3:
    plot_path(ax, path)
    plt.show()
    
   



def test_make_occupancy_grid():
    
    map0 = ((10, 10), (1, 1), (9, 9), [])
    assert np.array_equal(make_occupancy_grid_from_map(map0, cell_size=1), np.zeros((10, 10))), "Test 1 - checking map 0 with cell size 10"
    
    map1 = ((10, 10), (1, 1), (9, 9), [(5, 5, 2)])
    assert np.array_equal(make_occupancy_grid_from_map(map1, cell_size=10), np.array([[1]])), "Test 1 - checking map 1 with cell size 10"
    assert np.array_equal(make_occupancy_grid_from_map(map1, cell_size=5), np.array([[1, 1], [1, 1]])), "Test 2 - checking map 1 with cell size 5"

    map1_cell_size_2_answer = np.array([[0, 0, 0, 0, 0],
        [0, 1, 1, 1, 0],
        [0, 1, 1, 1, 0],
        [0, 1, 1, 1, 0],
        [0, 0, 0, 0, 0]])
    assert np.array_equal(make_occupancy_grid_from_map(map1, cell_size=2), map1_cell_size_2_answer), "Test 3 - checking map 1 with cell size 2"

    map2 = ((100, 100), (1, 1), (9, 9), [(10, 10, 5), (90, 90, 5)])
    map2_answer = np.array([[1, 0, 0, 0, 0], 
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 1]])

    occupancy_grid1 = np.array([[0, 0, 0],
        [0, 0, 0],
        [0, 0, 0]])

    adjacency_matrix1 = np.array([[0., 1., 0., 1., 0., 0., 0., 0., 0.],
        [1., 0., 1., 0., 1., 0., 0., 0., 0.],
        [0., 1., 0., 0., 0., 1., 0., 0., 0.],
        [1., 0., 0., 0., 1., 0., 1., 0., 0.],
        [0., 1., 0., 1., 0., 1., 0., 1., 0.],
        [0., 0., 1., 0., 1., 0., 0., 0., 1.],
        [0., 0., 0., 1., 0., 0., 0., 1., 0.],
        [0., 0., 0., 0., 1., 0., 1., 0., 1.],
        [0., 0., 0., 0., 0., 1., 0., 1., 0.]])

    assert np.array_equal(make_adjacency_matrix_from_occupancy_grid(occupancy_grid1), adjacency_matrix1)

    occupancy_grid2 = np.array([[1, 1, 1],
        [1, 1, 1],
        [1, 1, 1]])

    adjacency_matrix2 = np.zeros((occupancy_grid2.size, occupancy_grid2.size))

    assert np.array_equal(make_adjacency_matrix_from_occupancy_grid(occupancy_grid2), adjacency_matrix2)

    occupancy_grid3 = np.array([[0, 1, 0],
        [0, 1, 0],
        [0, 1, 0]])

    adjacency_matrix3 = np.array([[0., 0., 0., 1., 0., 0., 0., 0., 0.],
        [0., 0., 0., 0., 0., 0., 0., 0., 0.],
        [0., 0., 0., 0., 0., 1., 0., 0., 0.],
        [1., 0., 0., 0., 0., 0., 1., 0., 0.],
        [0., 0., 0., 0., 0., 0., 0., 0., 0.],
        [0., 0., 1., 0., 0., 0., 0., 0., 1.],
        [0., 0., 0., 1., 0., 0., 0., 0., 0.],
        [0., 0., 0., 0., 0., 0., 0., 0., 0.],
        [0., 0., 0., 0., 0., 1., 0., 0., 0.]])

    assert np.array_equal(make_adjacency_matrix_from_occupancy_grid(occupancy_grid3), adjacency_matrix3)

    print('All tests passed')

test_make_occupancy_grid()

def passing_map_data(map_data, cell_size):
    grid_size, start_pos, goal_pos, obstacles = map_data
    occupancy_grid = make_occupancy_grid_from_map(map_data, cell_size)
    adjacency_matrix = make_adjacency_matrix_from_occupancy_grid(occupancy_grid)
    predecessors = get_predecessors_grid(adjacency_matrix)
    print('dimensions of matrix are', predecessors.shape)
    path = get_path_from_predecessors(predecessors, map_data, cell_size)
    return path



def test_get_path():
    cell_size = 1
    print('testing path for map0')
    map0 = ((10, 10), (1, 1), (9, 9), [])
    expected_distance0 = 16 # 8 across 8 down
    map_data = map0
    actual_distance0 = len(passing_map_data(map_data, cell_size))
    
    assert actual_distance0-2 == expected_distance0, 'path for map0 failed!'

    cell_size = 1
    print('testing path for map1')
    map1 = ((10, 10), (1, 1), (9, 9), [(5, 5, 2)])
    expected_distance1 = 16 # 8 across 8 down
    map_data = map1
    actual_distance1 = len(passing_map_data(map_data, cell_size))
    
    assert actual_distance0-2 == expected_distance0, 'path for map1 failed!'

    cell_size = 10
    print('testing path for map2')
    map2 = ((100, 100), (1, 1), (9, 9), [(10, 10, 5), (90, 90, 5)])
    map_data = map2
    actual_distance2 = len(passing_map_data(map_data, cell_size))

    
    assert actual_distance2 == 1, 'path for map2 failed!'
    print('All tests passed for Task 1!')
    
test_get_path()

def test_occupancy_grid():
    test_make_occupancy_grid()
    pass

def occupancy_grid(file, cell_size=5):

    fig = plt.figure()
    ax = fig.add_subplot(111)
    ax.set_axis_off()

    map_data = read_map_from_file(file)
    plot_map(ax, map_data)
    grid = make_occupancy_grid_from_map(map_data, cell_size)
    adjacency_matrix = make_adjacency_matrix_from_occupancy_grid(grid)
    #You'll need to edit the line below to use Scipy's shortest graph function to find the path for us
    predecessors = '?????'
    path = get_path_from_predecessors(predecessors, map_data, cell_size)
    plot_path(ax, path)

    plt.show()

'''
==============================
The code below here is for your RRT solution
==============================
'''
map_data = read_map_from_file(filename)
grid_size, start_pos, goal_pos, obstacles = map_data

class Node:
    def __init__(self, x, y, parent=None):
        self.x = x
        self.y = y
        self.parent = parent
map_data = read_map_from_file(filename)
grid_size, start_pos, goal_pos, obstacles = map_data

def read_map_from_file(filename):
    '''
    This functions reads a csv file describing a map and returns the map data
    Inputs:
        - filename (string): name of the file to read
    Outputs:
        - map (tuple): A map is a tuple of the form (grid_size, start_pos, goal_pos, [obstacles])
            grid_size is an tuple (length, height) representing the size of the map
            start_pos is a tuple (x, y) representing the x,y coordinates of the start position
            goal_pos is a tuple (x, y) representing the x,y coordinate of the goal position
            obstacles is a list of tuples. Each tuple represents a single  circular obstacle and is of the form (x, y, radius).
                x is an integer representing the x coordinate of the obstacle
                y is an integer representing the y coordinate of the obstacle
                radius is an integer representing the radius of the obstacle
    '''

    #Your code goes here
    with open(filename, 'r', newline ='') as file:
        old_data = csv.reader(file)

        data = [[int(value) for value in row]for row in list(old_data)] # converts into 
        grid_size = tuple(data[0])
        start_pos = tuple(data[1])
        goal_pos = tuple(data[2])
        obstacles = [tuple(row) for row in data[3:]]
        map_data = (grid_size, start_pos, goal_pos, obstacles)


        return map_data # returns a tuple of the tuples

step_size=7
cod = 10

class RRT:

    def __init__(self, map_data, step_size, num_points = 500, plot = True): # increase to 500 for more often rate of success
        self.map = map_data
        self.step_size = step_size
        self.num_points = num_points
        self.start, self.goal, self.obstacles = map_data[1],map_data[2],map_data[3]
        self.tree = [Node(*self.start)] # this starts the tree with the starting node 
        self.rand_list =[]
        self.plot = plot


    def find_rand_points(self):
        x_rand = random.uniform(0, self.map[0][0])
        y_rand = random.uniform(0, self.map[0][1])
        random_coordinates = (x_rand, y_rand)
        self.rand_list.append(random_coordinates)
        return random_coordinates 
    
    

    def collides_with_obstacle(self, x, y):
        for obs_x_center, obs_y_center, radius in self.obstacles:
            if math.sqrt((obs_x_center- x)**2 +(obs_y_center- y)**2 )<radius:
                return True
        return False
    

    def steer_towards(self, nearest_node, random_point, step_size):
        """
        given the nearest node, random_point and step_size, travels towards the random_point and gives
        a new node which is a distance stepsize towards the random_point also whiles checking
        if it intersects an obstacle.
        """
        x_nearest_node, y_nearest_node = nearest_node.x, nearest_node.y
        x_random_point, y_random_point = random_point

        dist = math.sqrt((x_random_point-x_nearest_node)**2+(y_random_point-y_nearest_node)**2)
        # finds new node using the direction of the random point from nearest node
        x_new_node = x_nearest_node + ((x_random_point-x_nearest_node)/dist)*step_size 
        y_new_node = y_nearest_node + ((y_random_point-y_nearest_node)/dist)*step_size 

        new_node = (x_new_node, y_new_node)#
        num_steps = 100
        #checks incrementally along the line from nearest_node to new node to see if it


        #intersects with any obstacles
        for i in range(1, num_steps):
            x_step = x_nearest_node + ((i / num_steps) * (x_new_node - x_nearest_node))
            y_step = y_nearest_node + ((i / num_steps) * (y_new_node - y_nearest_node))
            for obs_x_center, obs_y_center, radius in self.obstacles:
                if  self.collides_with_obstacle(x_step, y_step):
                    return None  
        return new_node


    def finds_nearest_node(self, random_point): 
        """
        Given a random point iterates throight the nodes in tree and finds the minimum "
        distance the node with the minimum distance becomes the nearest node to the random point/node"
        """
        nearest_node = None
        min_dist = 9999
        for node in self.tree:
            distance = math.sqrt((node.x -random_point[0])**2 + (node.y-random_point[1])**2)
            if distance < min_dist:
                min_dist = distance
                nearest_node = node
        return nearest_node
    
    

    def continue_the_tree(self):
        """
        strings together the functions
        """
        random_point = self.find_rand_points()
        nearest_node = self.finds_nearest_node(random_point)
        new_node = self.steer_towards(nearest_node, random_point, self.step_size)
        if new_node:
            self.tree.append(Node(new_node[0], new_node[1], parent = nearest_node))
        

    def get_path(self):
        path = []
        node = self.tree[-1]  # Start from the goal node (last node in the tree)
        path.append((self.map[2][0], self.map[2][1]))

        while node:
            path.append((node.x, node.y))  # Add the node's coordinates to the path
            node = node.parent  # Move to the parent node

        return path[::-1]
    


    def estimated_goal_reached(self, cod): # cod stands for close enough distance(is the point close enough to the goal, for it 'to be reached')
        """
        checks if node is close enough to the goal point and stops the algorithm"
        """
        nearest_node = self.finds_nearest_node(self.goal)
        if nearest_node:
            if (nearest_node.x - self.goal[0])**2 + (nearest_node.y - self.goal[1])**2 <= cod**2:
                return True
        return False


    def plot_map(self, ax, map_data):
        '''
        This function plots a map given a description of the map
        Inputs:
        ax (matplotlib axis) - the axis the map should be drawn on
        map_data - a tuple describing the map. See definition in read_map_from_file function for details.
        '''
        if map_data:
            start_pos = map_data[1]
            goal_pos = map_data[2]
            obstacles = map_data[3]

        ax.plot(goal_pos[0], goal_pos[1], 'r*', label = 'Goal')
        ax.plot(start_pos[0], start_pos[1], 'b*', label = 'Start')

        for obstacle in obstacles:
            #Obstacle[0] is x position, [1] is y position and [2] is radius
            c_patch = plt.Circle((obstacle[0], obstacle[1]), obstacle[2], color='red')
            ax.add_patch(c_patch)
        


    def plot_path(self, ax):  
        
        for node in self.tree:
            if node.parent is not None:  
                ax.plot([node.x, node.parent.x], [node.y,node.parent.y], linewidth = 2, color = 'blue')
        path = self.get_path()


        x_path = [point[0] for point in path]
        y_path = [point[1] for point in path]


        ax.plot(x_path, y_path, linewidth = 2, color = 'green', label = 'Final path')
       
        rand_x = [point[0] for point in self.rand_list]
        rand_y = [point[1] for point in self.rand_list]
        ax.scatter(rand_y, rand_x, color='gray', s=10, label='Random Points')

        ax.legend()


    def plot_path_and_map(self, ax):
        if not self.plot:
            return 
        fig, ax = plt.subplots()
        self.plot_map(ax, map_data)
        self.plot_path(ax)
        plt.show()

    def rrt(self, cod):
        """
        main
        gets a random point
        finds nearest node
        travels along direction of nearest node to random point whiles checkin it does not hit an obstacle to find new node
        adds new node to the tree 
        checks if its close enough to the goal
        prints path 
        plots map 
        plots path
        """
       
        for i in range(self.num_points):
            self.continue_the_tree()
           
            if self.estimated_goal_reached(cod):
                print('Path found! for rrt method')
                print(self.get_path())
                break
        
        if len(self.rand_list) < 500:
            if map_data == 'map1.csv' or 'map2.csv' or 'map3.csv':
                self.plot_path_and_map(ax)
        
        path = []



def main():
    rrt_solver = RRT(map_data, step_size = 7)
    rrt_solver.rrt(cod)

main()



def test_rrt():
    cod =1
    print('testing path for map0')
    map0 = ((10, 10), (1, 1), (9, 9), []) # with no obstacle
    rrt_solver = RRT(map0, step_size = 1, plot = False)
    rrt_solver.rrt(cod)
    path = rrt_solver.get_path()
    if path:
        assert path[0] == map0[1], ' Test 1 failed the start position is incorrect'
        assert path[-1] == map0[2], ' Test 2 failed the goal position is incorrect'

    print('testing path for map1')
    map1 = ((10, 10), (1, 1), (9, 9), [(5, 5, 2)])
    rrt_solver = RRT(map1, step_size = 1, plot = False) 
    rrt_solver.rrt(cod)
    path = rrt_solver.get_path()
    if path:
        assert path[0] == map0[1], ' Test 1 failed the start position is incorrect'
        assert path[-1] == map0[2], ' Test 2 failed the goal position is incorrect'
        obstacles = map1[3]
        for node_x, node_y in path:
            for x1, y1, r in obstacles: 
                assert (node_x-x1)**2 + (node_y -y1)**2 >= r**2, 'Path within obstacles'
 
    print('testing path for map2')
    map2 = ((100, 100), (1, 1), (9, 9), [(10, 10, 5), (90, 90, 5)])
    rrt_solver = RRT(map2, step_size = 1, plot = False) 
    rrt_solver.rrt(cod)
    path = rrt_solver.get_path()
   
    assert (path[-2][0]-map2[2][0])**2 + ( path[-2][1] - map2[2][1])**2 > cod, 'Path should not have been found'
    print('All tests passed for rrt')

  
test_rrt()
## in the code below the rrt(args.file) function has not been defined as i have used a class instead of seperate functions
'''

==============================
The code below here is used to read arguments from the terminal, allowing us to run different parts of your code.
You should not need to modify this
==============================
'''

def main():

    parser = argparse.ArgumentParser(description=" Path planning Assignment for CPA 2024/25")
    parser.add_argument('--rrt', action='store_true')
    parser.add_argument('-test_rrt', action='store_true')
    parser.add_argument('--occupancy', action='store_true')
    parser.add_argument('-test_occupancy', action='store_true')
    parser.add_argument('-file')
    parser.add_argument('-cell_size', type=int)

    args = parser.parse_args()

    if args.occupancy:
        if args.file is None:
            print("Error - Occupancy grid requires a map file to be provided as input with -file <filename>")
            exit()
        else:
            if args.cell_size:
                occupancy_grid(args.file, args.cell_size)
            else:
                occupancy_grid(args.file)

    if args.test_occupancy:
        print("Testing occupancy_grid")
        test_occupancy_grid()

    if args.test_rrt:
        print("Testing RRT")
        test_rrt()
    
    if args.rrt:
        if args.file is None:
            print("Error - RRT requires a map file to be provided as input with -file <filename>")
            exit()
        else:
            rrt(args.file)

if __name__ == "__main__":
    main()



