from heapq import heappop, heappush


class ISol:
    def __init__(self, nodes):
        self.nodes = nodes


class Constraint:
    def __init__(self, robot_id, step, node):
        self.step = step
        self.node = node
        self.robot_id = robot_id


class CTNode:
    def __init__(self):
        self.sols = None
        self.paths = None
        self.total_cost = None
        self.constraints = []
        self.costs = []
        self.npcols = []
        self.sum_npcols = 0
        self.sum_n_colls = 0

    def update_ctnode(self, paths=None):
        if paths:
            self.paths = paths
            self.sols = [ISol(p) for p in self.paths]
        self.costs = [len(s) for s in self.paths]
        self.total_cost = sum(self.costs)
        self.max_cost = max(self.costs)
        self.npcols = [0 for p in self.paths]
        self.sum_npcols = sum(self.npcols)

    def update_ctnode_one_path(self, path, ind, sum_npcol=0):
        self.paths[ind] = path
        self.sols = [ISol(p) for p in self.paths]
        self.costs = [len(s) for s in self.paths]
        self.total_cost = sum(self.costs)
        self.max_cost = max(self.costs)
        self.npcols[ind] = sum_npcol
        self.sum_npcols = sum(self.npcols)

    def update_sum_n_colls(self, sum_n_colls):
        self.sum_n_colls = sum_n_colls


class CT:
    def __init__(self, paths):

        # init node
        ct_node = CTNode()
        ct_node.constraints = []
        ct_node.update_ctnode(paths)

        # initialize list
        self.count = 0
        # self.ct = [(ct_node.max_cost, 0, ct_node)]
        # self.ct = [(ct_node.max_cost, ct_node.total_cost, 0, ct_node)]
        # self.ct = [(ct_node.total_cost, ct_node.max_cost, 0, ct_node)]
        # self.ct = [(ct_node.max_cost, ct_node.total_cost, 0, 0, ct_node)]
        self.ct = [(ct_node.max_cost, 0, ct_node.total_cost, 0, ct_node)]
        # self.ct = [(0, ct_node.max_cost, ct_node.total_cost, 0, ct_node)]

    def get_ct_node(self):
        node = heappop(self.ct)
        return node[-1]

    def add_ct_node(self, ct_nodes):
        for ctn in ct_nodes:
            self.count += 1
            # heappush(self.ct, (ctn.max_cost, self.count, ctn))
            # heappush(self.ct, (ctn.max_cost, ctn.total_cost, self.count, ctn))
            # heappush(self.ct, (ctn.total_cost, ctn.max_cost, self.count, ctn))
            # heappush(self.ct, (ctn.max_cost, ctn.total_cost, ctn.sum_npcols ,self.count, ctn))
            # heappush(self.ct, (ctn.max_cost, ctn.sum_npcols, ctn.total_cost, self.count, ctn))
            heappush(self.ct, (ctn.max_cost, ctn.sum_n_colls, ctn.total_cost, self.count, ctn))
            # heappush(self.ct, (ctn.sum_n_colls ,ctn.max_cost, ctn.total_cost, self.count, ctn))
