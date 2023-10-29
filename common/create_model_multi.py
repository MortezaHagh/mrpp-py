import numpy as np
import matplotlib.pyplot as plt
from common.model_inputs import ModelInputs


class Map(object):
    def __init__(self, inputs):
        self.lim = inputs.lim
        self.x_min = inputs.x_min
        self.y_min = inputs.y_min
        self.x_max = inputs.x_max
        self.y_max = inputs.y_max
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1


class Robot(object):
    def __init__(self, map, xs, ys, xt, yt, heading, id, nodes_count):

        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt
        self.dir = np.deg2rad(heading)
        self.start_node = (self.ys - map.y_min)*(map.nx) + self.xs-map.x_min
        self.goal_node = (self.yt - map.y_min)*(map.nx) + self.xt-map.x_min

class RobotN(object):
    def __init__(self, nodes, start_node, goal_node, heading):

        self.xs = nodes.x[start_node]
        self.ys = nodes.y[start_node]
        self.xt = nodes.x[goal_node]
        self.yt = nodes.y[goal_node]
        self.dir = np.deg2rad(heading)
        self.start_node = start_node
        self.goal_node = goal_node


class Obstacles(object):
    def __init__(self, map, inputs):
        self.r = 0.25
        self.x = inputs.x_obst
        self.y = inputs.y_obst
        self.count = len(self.x)
        self.nodes = [(y-map.y_min)*map.nx + x -
                      map.x_min for x, y in zip(self.x, self.y)]

class ObstaclesN(object):
    def __init__(self, map, nodes, inputs):
        self.r = 0.25
        self.x = [nodes.x[n] for n in inputs.obst_nodes] 
        self.y = [nodes.y[n] for n in inputs.obst_nodes] 
        self.count = len(inputs.obst_nodes)
        self.nodes = inputs.obst_nodes

class Nodes(object):
    def __init__(self, map):
        self.count = map.nx*map.ny
        self.x = [x for x in range(map.x_min, map.x_max+1)]*map.ny
        self.y = [y for y in range(map.y_min, map.y_max+1)for x in range(map.nx)]


class CreateModel(object):
    def __init__(self, map_id=1, nr=10, model_path=None):
        # print('Create Base Model - Multi')
        
        # model inputs
        inputs = ModelInputs(map_id=map_id, nr=nr, model_path=model_path)

        # Map
        map = Map(inputs)
        self.map = map
        
        # Nodes
        self.nodes = Nodes(map)
        
        # Obstacles
        if inputs.method == "node":
            self.obsts = ObstaclesN(map, self.nodes, inputs)
        else: # coords
            self.obsts = Obstacles(map, inputs)

        # Robot
        self.robot_count = inputs.robot_count
        heading = inputs.heading
        self.robots = []

        if inputs.method == "node":
            s_nodes = inputs.s_nodes
            g_nodes = inputs.g_nodes
            for i in range(self.robot_count):
                self.robots.append(RobotN(self.nodes, s_nodes[i], g_nodes[i], heading[i]))
        else: # coords
            xs = inputs.xs
            ys = inputs.ys
            xt = inputs.xt
            yt = inputs.yt
            for i in range(self.robot_count):
                self.robots.append(Robot(map, xs[i], ys[i], xt[i], yt[i], heading[i], i, self.nodes.count))

        # robot
        self.robot = 0
