import numpy as np
from common.angle_diff import angle_diff
from common.cal_distance import cal_distance
from common.support import Closed, Open
from heapq import heappop, heappush


class TopNode(object):
    def __init__(self):
        self.ind = 0
        self.dir = 0
        self.node = 0
        self.p_node = 0
        self.g_cost = np.inf
        self.f_cost = np.inf
        self.visited = False
        self.step = 0


class Start:
    def __init__(self, node, x, y):
        self.node = node
        self.x = x
        self.y = y


class AStar:
    def __init__(self, model, i):

        # setting
        self.h_coeff = 1.0
        self.dir_coeff = 0.0
        self.gcost_coeff = 1.0

        # initialize
        self.model = model
        self.model.robot = model.robots[i]
        self.initialize()  # astar
        # self.astar()

    def initialize(self):

        # start
        from_goal = True
        if from_goal:
            self.start = Start(self.model.goal_node, self.model.xt, self.model.yt)
            self.goal = Start(self.model.start_node, self.model.xs, self.model.ys)
        else:
            self.start = Start(self.model.start_node, self.model.xs, self.model.ys)
            self.goal = Start(self.model.goal_node, self.model.xt, self.model.yt)

        # pcat: probabilistic conflict avoidance table
        # dcat: deterministic conflict avoidance table
        self.pcat = None
        self.dcat = None

        # g_costs of nodes
        self.g_costs = [None for i in range(self.model.nodes.count)]

        # top node and open
        top_node = self.create_top_node()
        self.top_node = top_node
        self.open = Open(top_node)
        self.open.nodes = [top_node.node]
        self.g_costs[top_node.node] = 0

        # closed
        self.closed = Closed()
        self.closed.count += 1
        self.closed.nodes.append(top_node.node)

    # **************************** astar ****************************

    def astar(self):
        while self.top_node.node != self.goal.node:

            # finding neighbors (successors)
            feas_neighbors = self.expand()

            # update or extend Open list with the successor nodes
            self.update_open(feas_neighbors)

            # select new Top Node
            self.select_top_node()

        # optimal paths
        self.path_nodes = self.optimal_path(self.goal.node)

        # # create sol
        # self.create_sol()

    def expand(self):
        feas_neighbors = []
        neghbors = self.model.neighbors[self.top_node.node]
        for neigh in neghbors:
            if not (neigh.node in self.closed.nodes):
                feas_neighb = TopNode()
                feas_neighb.dir = neigh.dir
                feas_neighb.node = neigh.node
                feas_neighb.p_node = self.top_node.node

                # if self.top_node.node == self.model.robot.goal_node:
                #     dir_cost = 0
                # else:
                #     dir_cost = int(not (neigh.dir-self.top_node.dir) == 0)*self.dir_coeff

                feas_neighb.g_cost = self.top_node.g_cost + neigh.cost  # + dir_cost
                h_cost = cal_distance(self.goal.x, self.goal.y, neigh.x, neigh.y, self.model.dist_type)
                feas_neighb.f_cost = feas_neighb.g_cost + h_cost*self.h_coeff
                feas_neighb.step = self.top_node.step + 1
                feas_neighbors.append(feas_neighb)

        return feas_neighbors

    def update_open(self, neighbors):
        if neighbors == []:
            return
        for neigh in neighbors:
            if neigh.node in self.open.nodes:
                ind = self.open.nodes.index(neigh.node)
                if neigh.f_cost < self.open.list[ind].f_cost:
                    self.open.list[ind] = neigh
                    self.open.list[ind].ind = ind
            else:
                self.open.count += 1
                self.open.list.append(neigh)
                self.open.nodes.append(neigh.node)
                self.open.list[-1].ind = self.open.count-1

    def select_top_node(self):
        inds = [op.ind for op in self.open.list if op.visited == False]
        if len(inds) <= 0:
            print(" error: Astar failed to find a path, impossible!")
            raise

        f_costs = [self.open.list[ind].f_cost for ind in inds]
        if self.model.expand_method == 'random' or self.top_node.node == self.model.robot.goal_node:
            min_ind = np.argmin(f_costs)
        top_ind = inds[min_ind]
        self.open.list[top_ind].visited = True
        self.top_node = self.open.list[top_ind]
        self.closed.count += 1
        self.closed.nodes.append(self.top_node.node)
        self.g_costs[self.top_node.node] = self.top_node.g_cost

    def optimal_path(self, node):
        path_nodes = [node]
        parent_ind = self.open.nodes.index(node)
        parent_node = self.open.list[parent_ind].p_node
        while parent_node != self.start.node:
            path_nodes.append(parent_node)
            parent_ind = self.open.nodes.index(parent_node)
            parent_node = self.open.list[parent_ind].p_node

        path_nodes.append(self.start.node)
        return path_nodes

    def create_top_node(self):
        top_node = TopNode()
        top_node.ind = 0
        top_node.visited = True
        top_node.node = self.start.node
        top_node.p_node = self.start.node
        h_cost = cal_distance(self.start.x, self.start.y,
                              self.goal.x, self.goal.y, self.model.dist_type)
        top_node.g_cost = 0
        top_node.f_cost = h_cost * self.h_coeff
        self.g_costs[top_node.node] = 0
        return top_node

    def get_g_cost(self, node):
        if self.g_costs[node] is None:
            self.explore(node)
        return self.g_costs[node]*self.gcost_coeff

    def get_parent_node(self, node):
        if self.g_costs[node] is None:
            self.explore(node)
        else:
            ind = self.open.nodes.index(node)
            if not self.open.list[ind].visited:
                self.explore(node)
        p_node = self.open.list[ind].p_node
        return p_node

    def get_all_parent_nodes(self, node):
        if not node in self.open.nodes:
            self.explore(node)
        else:
            ind = self.open.nodes.index(node)
            if not self.open.list[ind].visited:
                self.explore(node)
        p_node = self.open.list[ind].p_node
        p_cost = self.g_costs[p_node]
        neighbors = self.model.neighbors[node]
        neigh_nodes = [n.node for n in neighbors if self.get_g_cost(n.node) == p_cost]
        if p_cost == 0:
            neigh_nodes = []
        else:
            neigh_nodes.remove(p_node)
        return p_node, p_cost, neigh_nodes

    def explore(self, node_number):
        while self.top_node.node != node_number:

            # finding neighbors (successors)
            feas_neighbors = self.expand()

            # update or extend Open list with the successor nodes
            self.update_open(feas_neighbors)

            # select new Top Node
            self.select_top_node()

    # ----------------------------- for mstar -------------------------

    def get_all_paths_from_node(self, inode):
        ''' only branch at start node
        '''
        path_nodes = self.optimal_path(inode)
        path_costs = [self.g_costs[n] for n in path_nodes]

        all_path_nodes = []
        all_path_costs = []
        inp_node = inode
        inp_cost = self.g_costs[inode]
        all_path_nodes_set = set(path_nodes)
        p_node, p_cost, p_subs_nodes = self.get_all_parent_nodes(inp_node)
        if len(p_subs_nodes) > 0:
            all_path_nodes = [[inp_node] for j in range(len(p_subs_nodes))]
            all_path_costs = [[inp_cost] for j in range(len(p_subs_nodes))]
            for i, node in enumerate(p_subs_nodes):
                while node != self.model.robot.goal_node:
                    all_path_nodes[i].append(node)
                    all_path_costs[i].append(p_cost)
                    all_path_nodes_set.add(node)
                    p_node, p_cost, neigh_nodes = self.get_all_parent_nodes(node)
                    neigh_nodes.append(p_node)
                    node = p_node
                    while len(neigh_nodes) > 0:
                        p_n = neigh_nodes.pop()
                        if p_n in all_path_nodes_set:
                            continue
                        else:
                            node = p_n
                            break
                all_path_nodes[i].append(self.model.robot.goal_node)
                all_path_costs[i].append(0)
        all_path_nodes.insert(0, path_nodes)
        all_path_costs.insert(0, path_costs)

        return all_path_nodes, all_path_costs
