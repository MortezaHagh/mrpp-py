import copy
import numpy as np
from common.astar import AStar


class JTopNode(object):
    def __init__(self):
        self.hasho = None
        self.p_hasho = None
        self.node = []
        self.p_node = []
        self.p_cost = 0
        self.f_cost = np.inf
        self.reached_i = []
        self.reached_c = []


class AstarMulti:
    def __init__(self, model, setting_mrpp):
        
        self.success = True

        # setting
        self.op_method = setting_mrpp["op_method"]

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        # initialize
        self.initialize()

    def initialize(self):

        # Initialize Astars
        for i in range(self.model.robot_count):
            try:
                ast = AStar(copy.copy(self.model), i)
                ast.astar()
            except:
                self.success = False
                break

