import numpy as np


class Neighbor(object):
    def __init__(self):
        self.x = 0
        self.y = 0
        self.dir = 0
        self.cost = 0
        self.node = 0


class Closed(object):
    def __init__(self):
        self.count = 0
        self.nodes = []


class TopNode(object):
    def __init__(self):
        self.ind = 0
        self.dir = 0
        self.node = 0
        self.p_node = 0
        self.g_cost = np.inf
        self.f_cost = np.inf
        self.visited = False


class Open(object):
    def __init__(self, top_node):
        self.count = 1
        self.list = [top_node]
        self.nodes = [top_node.node]


class SolM(object):
    def __init__(self):
        self.succeeded = False
        self.proc_time = 0
        self.paths = []


class JOpen(object):
    def __init__(self):
        self.count = 0
        self.list = []
        self.hashs = []
        # self.nodes = []
