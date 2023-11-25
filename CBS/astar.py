import numpy as np
from common.support import Neighbor
from common.cal_distance import cal_distance
from common.support import Closed, Open
from heapq import heappop, heappush
# from common.angle_diff import angle_diff


class TopNode(object):
    def __init__(self):
        self.ind = 0
        self.node = (0, 0)
        self.p_node = (0, 0)
        self.g_cost = np.inf
        self.f_cost = np.inf
        self.step = 0
        self.n_pcol = 0
        self.done = False


class Start:
    def __init__(self, node, x, y, step):
        self.node = (node, step)
        self.x = x
        self.y = y
        self.node_num = node
        self.step = step


class AStar:
    def __init__(self, model, ind, all_paths=None, dcat=None):

        # setting
        self.h_coeff = 1.0
        self.dir_coeff = 0.0
        self.gcost_coeff = 1.0

        # initialize
        self.model = model
        self.model.robot = model.robots[ind]
        self.robot_ind = ind
        self.all_paths = all_paths
        self.dcat = dcat

        # pcat: probabilistic conflict avoidance table
        # dcat: deterministic conflict avoidance table

        self.initialize()  # astar
        # self.astar()

    def initialize(self):

        #
        self.success = False
        self.sum_npcol = 0

        # dcat - max_step
        self.max_step = None
        if self.dcat:
            for k, v in self.dcat.items():
                if self.model.robot.goal_node in v:
                    self.max_step = k + 1
                    break

        # start
        self.from_goal = False  # True
        if self.from_goal:
            self.start = Start(self.model.robot.goal_node, self.model.robot.xt, self.model.robot.yt, 0)
            self.goal = Start(self.model.robot.start_node, self.model.robot.xs, self.model.robot.ys, self.max_step)
        else:
            self.start = Start(self.model.robot.start_node, self.model.robot.xs, self.model.robot.ys, 0)
            self.goal = Start(self.model.robot.goal_node, self.model.robot.xt, self.model.robot.yt, self.max_step)

        # # g_costs of nodes
        # self.g_costs = [None for i in range(self.model.nodes.count)]

        # top node and open
        top_node = self.create_top_node()
        self.top_node = top_node
        self.open = Open(top_node)
        self.open.nodes = [top_node.node]

        # self.g_costs[top_node.node] = 0

        # closed
        self.closed = Closed()
        self.closed.count += 1
        self.closed.nodes.append(top_node.node)
        self.heap = [((top_node.f_cost, top_node.g_cost, top_node.n_pcol, top_node.ind))]

        # statistics
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0     

    # **************************** astar ****************************

    def astar(self):
        while True:

            # check goal
            if self.top_node.node[0] == self.goal.node[0]:
                if self.goal.node[1]:
                    if self.top_node.node[1] >= self.goal.node[1]:
                        self.goal.node = self.top_node.node
                        self.success = True
                        break
                else:
                    self.goal.node = self.top_node.node
                    self.success = True
                    break

            #  avoid staying at one node forever
            if self.goal.node[1]:
                if (self.goal.node[1]+100) < self.top_node.node[1]:
                    break

            # finding neighbors (successors)
            feas_neighbors = self.expand()

            # update or extend Open list with the successor nodes
            self.update_open(feas_neighbors)

            # select new Top Node
            if not self.select_top_node():
                break

        # optimal paths
        self.path_nodes = self.optimal_path(self.goal.node)

        # # create sol
        # self.create_sol()

    def expand(self):

        # successors
        feas_neighbors = []
        neghbors = self.model.neighbors[self.top_node.node[0]][:]

        # add stop move
        idle_node = Neighbor()
        idle_node.cost = 1
        idle_node.node = self.top_node.node[0]
        idle_node.x = self.model.nodes.x[self.top_node.node[0]]
        idle_node.y = self.model.nodes.y[self.top_node.node[0]]
        if idle_node.node == self.model.robot.goal_node:
            idle_node.cost = 0.01
        neghbors.append(idle_node)

        #
        for neigh in neghbors:

            feas_neighb = TopNode()
            feas_neighb.step = self.top_node.step + 1
            feas_neighb.node = (neigh.node, feas_neighb.step)

            #
            if feas_neighb.node in self.closed.nodes:
                continue

            feas_neighb.p_node = self.top_node.node
            feas_neighb.g_cost = self.top_node.g_cost + neigh.cost  # + dir_cost
            h_cost = cal_distance(self.goal.x, self.goal.y, neigh.x, neigh.y, self.model.dist_type)
            feas_neighb.f_cost = feas_neighb.g_cost + h_cost*self.h_coeff

            #
            n_colls = self.call_coll_all_paths(neigh.node, self.top_node.node[0], self.top_node.node[1]+1)
            feas_neighb.n_pcol = n_colls

            #
            self.n_expanded_1 += 1
            if self.check_constraint(neigh.node, self.top_node.node[0], self.top_node.node[1]+1):
                continue

            #
            self.n_expanded_2 += 1
            feas_neighbors.append(feas_neighb)

        return feas_neighbors

    def update_open(self, neighbors):
        if neighbors == []:
            return

        for neigh in neighbors:
            add_open = False
            if neigh.node in self.open.nodes:
                ind = self.open.nodes.index(neigh.node)
                prev_cost = self.open.list[ind].f_cost
                if neigh.f_cost < prev_cost:
                    self.open.list[ind].done = True
                    add_open = True
            else:
                add_open = True

            if add_open:
                neigh.ind = self.open.count
                self.open.count += 1
                self.open.list.append(neigh)
                heappush(self.heap, (neigh.f_cost, neigh.g_cost, neigh.n_pcol, neigh.ind))
                self.open.nodes.append(neigh.node)

    def select_top_node(self):
        try:
            c1, c2, c3, ind = heappop(self.heap)
        except:
            return False
        node = self.open.list[ind]
        while node.done:
            c1, c2, c3, ind = heappop(self.heap)
            node = self.open.list[ind]
        self.top_node = node
        self.closed.count += 1
        self.closed.nodes.append(self.top_node.node)
        # self.g_costs[self.top_node.node] = self.top_node.g_cost
        return True

    def optimal_path(self, node):
        path_nodes = [node[0]]
        parent_ind = self.open.nodes.index(node)
        parent_node = self.open.list[parent_ind].p_node
        while parent_node != self.start.node:
            path_nodes.append(parent_node[0])
            parent_ind = self.open.nodes.index(parent_node)
            parent_node = self.open.list[parent_ind].p_node
            self.sum_npcol += self.open.list[parent_ind].n_pcol

        path_nodes.append(self.start.node[0])
        if not self.from_goal:
            path_nodes.reverse()

        # #
        # for i in range(len(path_nodes)-1,0,-1):
        #     if path_nodes[i] == path_nodes[i-1]:
        #         del path_nodes[i]
        #     else:
        #         break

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
        # self.g_costs[top_node.node] = 0
        return top_node

    def call_coll_all_paths(self, node, p_node, step):

        if not self.all_paths:
            return 0

        other_paths = self.all_paths[:]
        other_paths.pop(self.robot_ind)

        n_collisions = 0
        for opath in other_paths:
            if opath is None:
                continue
            max_step = len(opath)-1
            if step > max_step:
                curr_step = max_step
                prev_step = max_step
            else:
                curr_step = step
                prev_step = step-1

            if node == opath[curr_step]:    # collision type 2
                n_collisions += 1
            elif node == opath[prev_step]:    # collision type 1
                if p_node == opath[curr_step]:
                    n_collisions += 1
        return n_collisions

    def check_constraint(self, node, p_node, step):

        if not self.dcat:
            return False

        if step not in self.dcat.keys():
            return False

        dnodes = self.dcat[step]
        if node in dnodes:
            return True

        return False

    # def get_g_cost(self, node):
    #     if self.g_costs[node] is None:
    #         self.explore(node)
    #     return self.g_costs[node]*self.gcost_coeff

    # def get_parent_node(self, node):
    #     if self.g_costs[node] is None:
    #         self.explore(node)
    #     else:
    #         ind = self.open.nodes.index(node)
    #         if not self.open.list[ind].visited:
    #             self.explore(node)
    #     p_node = self.open.list[ind].p_node
    #     return p_node

    # def get_all_parent_nodes(self, node):
    #     if not node in self.open.nodes:
    #         self.explore(node)
    #     else:
    #         ind = self.open.nodes.index(node)
    #         if not self.open.list[ind].visited:
    #             self.explore(node)
    #     p_node = self.open.list[ind].p_node
    #     p_cost = self.g_costs[p_node]
    #     neighbors = self.model.neighbors[node]
    #     neigh_nodes = [n.node for n in neighbors if self.get_g_cost(n.node) == p_cost]
    #     if p_cost == 0:
    #         neigh_nodes = []
    #     else:
    #         neigh_nodes.remove(p_node)
    #     return p_node, p_cost, neigh_nodes

    # def explore(self, node_number):
    #     while self.top_node.node != node_number:

    #         # finding neighbors (successors)
    #         feas_neighbors = self.expand()

    #         # update or extend Open list with the successor nodes
    #         self.update_open(feas_neighbors)

    #         # select new Top Node
    #         self.select_top_node()

    # # todo
    # def get_all_paths_from_node(self, inode):
    #     ''' only branch at start node
    #     '''
    #     path_nodes = self.optimal_path(inode)
    #     path_costs = [self.g_costs[n] for n in path_nodes]

    #     all_path_nodes = []
    #     all_path_costs = []
    #     inp_node = inode
    #     inp_cost = self.g_costs[inode]
    #     all_path_nodes_set = set(path_nodes)
    #     p_node, p_cost, p_subs_nodes = self.get_all_parent_nodes(inp_node)
    #     if len(p_subs_nodes) > 0:
    #         all_path_nodes = [[inp_node] for j in range(len(p_subs_nodes))]
    #         all_path_costs = [[inp_cost] for j in range(len(p_subs_nodes))]
    #         for i, node in enumerate(p_subs_nodes):
    #             while node != self.model.robot.goal_node:
    #                 all_path_nodes[i].append(node)
    #                 all_path_costs[i].append(p_cost)
    #                 all_path_nodes_set.add(node)
    #                 p_node, p_cost, neigh_nodes = self.get_all_parent_nodes(node)
    #                 neigh_nodes.append(p_node)
    #                 node = p_node
    #                 while len(neigh_nodes) > 0:
    #                     p_n = neigh_nodes.pop()
    #                     if p_n in all_path_nodes_set:
    #                         continue
    #                     else:
    #                         node = p_n
    #                         break
    #             all_path_nodes[i].append(self.model.robot.goal_node)
    #             all_path_costs[i].append(0)
    #     all_path_nodes.insert(0, path_nodes)
    #     all_path_costs.insert(0, path_costs)

    #     return all_path_nodes, all_path_costs
