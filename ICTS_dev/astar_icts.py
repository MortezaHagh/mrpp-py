import copy
import numpy as np
from common.angle_diff import angle_diff
from common.cal_distance import cal_distance
from common.support import Closed, TopNode, Open

status_init_opt_paths = False


class AStar:
    def __init__(self, model, i):

        # setting
        self.h_coeff = 1.0
        self.dir_coeff = 0.0
        self.gcost_coeff = 1.0

        # initialize
        self.model = model
        self.model.robot = model.robots[i]

        #
        self.op_neighbors = {}

        # p_nodes - g_costs
        self.p_nodes = [None for i in range(self.model.nodes.count)]
        self.g_costs = [None for i in range(self.model.nodes.count)]

        # for all nodes
        for i in range(self.model.nodes.count):
            if i in self.model.obsts.nodes:
                continue

            if i == self.model.robot.goal_node:
                self.p_nodes[i] = i
                self.g_costs[i] = 0
                continue

            if self.g_costs[i] is not None:
                continue

            # run astar for this node as start
            self.initialize(i)
            self.astar()
            self.p_nodes[i] = self.top_node.p_node
            self.g_costs[i] = self.top_node.g_cost

    # -------------------------- initialize --------------------------

    def initialize(self, start_node):

        self.start_node = start_node
        self.xs = self.model.nodes.x[self.start_node]
        self.ys = self.model.nodes.y[self.start_node]

        # top node and open
        top_node = self.create_top_node()
        self.top_node = top_node
        self.open = Open(top_node)
        self.open.nodes = []

        # closed
        self.closed = Closed()
        self.closed.count += 1
        self.closed.nodes.append(top_node.node)

    # **************************** astar ****************************

    def astar(self):
        while self.top_node.node != self.start_node:

            # finding neighbors (successors)
            feas_neighbors = self.expand()

            # update or extend Open list with the successor nodes
            self.update_open(feas_neighbors)

            # select new Top Node
            flag_top_search = self.select_top_node()
            if not flag_top_search:
                return

        # optimal paths
        self.path_nodes = self.optimal_path(self.start_node)

        # # create sol
        # self.create_sol()

    # ---------------------------- expand ----------------------------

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
                h_cost = cal_distance(self.xs, self.ys, neigh.x, neigh.y, self.model.dist_type)
                feas_neighb.f_cost = feas_neighb.g_cost + h_cost*self.h_coeff
                feas_neighbors.append(feas_neighb)

        return feas_neighbors

    # ---------------------------- update_open ----------------------------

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

    # ---------------------------- select_top_node ----------------------------

    def select_top_node(self):
        inds = [op.ind for op in self.open.list if op.visited == False]
        if len(inds) <= 0:
            print(" error: Astar failed to find a path, impossible!")
            return False
            # raise

        f_costs = [self.open.list[ind].f_cost for ind in inds]
        if self.model.expand_method == 'random' or self.top_node.node == self.model.robot.goal_node:
            min_ind = np.argmin(f_costs)
        elif self.model.expand_method == 'heading':
            dtheta = [abs(angle_diff(self.top_node.dir, self.open.list[ind].dir)) for ind in inds]
            costs = [dtheta, f_costs]
            sorted_inds = np.lexsort(costs)
            min_ind = sorted_inds[0]
        top_ind = inds[min_ind]
        self.open.list[top_ind].visited = True
        self.top_node = self.open.list[top_ind]
        self.closed.count += 1
        self.closed.nodes.append(self.top_node.node)
        self.g_costs[self.top_node.node] = self.top_node.g_cost
        self.p_nodes[self.top_node.node] = self.top_node.p_node
        return True

    # ------------------------------ optimal_path ---------------------------

    def optimal_path(self, start_node):
        path_nodes = [start_node]
        parent_node = self.p_nodes[start_node]
        while parent_node != self.model.robot.goal_node:
            path_nodes.append(parent_node)
            parent_node = self.p_nodes[parent_node]

        path_nodes.append(self.model.robot.goal_node)
        return path_nodes

    # ----------------------------- create_top_node -------------------------

    def create_top_node(self):
        top_node = TopNode()
        top_node.ind = 0
        top_node.visited = True
        top_node.dir = self.model.robot.dir
        top_node.node = self.model.robot.goal_node
        top_node.p_node = self.model.robot.goal_node
        xs = self.model.nodes.x[self.start_node]
        ys = self.model.nodes.y[self.start_node]
        h_cost = cal_distance(xs, ys, self.model.robot.xt,
                              self.model.robot.yt, self.model.dist_type)
        top_node.g_cost = 0
        top_node.f_cost = h_cost * self.h_coeff
        self.g_costs[top_node.node] = 0
        return top_node

    # ----------------------------- for mrpp -------------------------

    def get_g_cost(self, node):
        if self.g_costs[node] == None:
            print("none gcost")
            raise
        return self.g_costs[node]*self.gcost_coeff

    def get_parent_node(self, node):
        if self.p_nodes[node] == None:
            print("none gcost")
            raise
        return self.p_nodes[node]

    def get_all_parent_nodes(self, node):
        if self.p_nodes[node] == None:
            print("none gcost")
            raise

        p_node = self.p_nodes[node]
        p_cost = self.g_costs[p_node]
        neighbors = self.model.neighbors[node]
        neigh_nodes = [n.node for n in neighbors if self.g_costs[n.node] == p_cost]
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

    # ----------------------------- get all opt paths -------------------------

    def get_all_opt_paths(self, node_i):
        node = node_i
        self.init_opt_paths = []
        status_init_opt_paths = False
        self.get_all_opt_paths_subrut(node=node, new_path=[])

        # nodes costs
        costs = []
        for p in self.init_opt_paths:
            new_cost = [self.g_costs[i] for i in p]
            costs.append(new_cost)

        return self.init_opt_paths, costs

    def get_all_opt_paths_subrut(self, node, new_path=None):
        ''' branch at each possible node
        '''

        global status_init_opt_paths

        new_path.append(node)

        # check goal
        if node == self.model.robot.goal_node:
            self.init_opt_paths.append(new_path)
            return

        # limit number of optimal paths
        if len(self.init_opt_paths) >= 1:
            status_init_opt_paths = True
            return

        # neighbors with min cost
        p_node, p_cost, neigh_nodes = self.get_all_parent_nodes(node)
        neigh_nodes.append(p_node)

        # branching
        for n in neigh_nodes:
            if not status_init_opt_paths:
                branch_path = copy.deepcopy(new_path)
                self.get_all_opt_paths_subrut(n, branch_path)

        return

    # -----------------------------  -------------------------
    def init_ict(self):
        self.ict_nc = {}
        self.ict_max_cost = {}
        self.icts_neighbors = {}
        # self.ict_closed = []

    def get_all_paths_with_cost(self, level_cost):

        #
        self.paths = []
        self.costs = []
        self.branch_count = 0

        start_node = self.model.robot.start_node
        start_cost = self.g_costs[start_node]

        self.get_all_paths_with_cost_subrut((start_node, start_cost), level_cost=level_cost,
                                            step=1, p_cost=start_cost, path=[])

        return self.paths

    def get_all_paths_with_cost_subrut(self, node_cost, level_cost, step=1, p_cost=None, path=[]):

        #
        if len(self.paths) >= 20:
            return

        # if self.branch_count > 10:
        #     return

        #
        start_node = node_cost[0]
        current_cost = node_cost[1]
        path.append(start_node)

        # update p_cost
        self.get_ict_nc(node_cost)
        d_lc = level_cost - current_cost
        p_cost = max(p_cost, current_cost)

        # check normal neghbors
        normal_neghbors = self.model.neighbors[start_node]
        for neigh in normal_neghbors:
            if self.g_costs[neigh.node] == (level_cost-step):
                if neigh.node not in self.icts_neighbors[start_node]:
                    self.ict_nc[(start_node, current_cost)].append((neigh.node, level_cost))
                    self.icts_neighbors[start_node].append(neigh.node)
                    #
                    self.get_icts_neighbors(neigh.node, level_cost)

        # check goal
        if (step == level_cost+1):
            if (start_node == self.model.robot.goal_node):
                self.paths.append(path)
                # self.costs.append(p_cost)
                # print("goal ...")
            # else:
                # print("fail ...")
            return

        # add next stall
        if d_lc == 1 and self.ict_max_cost[start_node] < level_cost:
            #
            if not (start_node == self.model.robot.goal_node):
                #
                self.ict_nc[(start_node, level_cost)] = self.ict_nc[(start_node, current_cost)][:]

                #
                self.ict_nc[(start_node, current_cost)].append((start_node, level_cost))
                self.ict_max_cost[start_node] = level_cost

        # go through nc neighbors
        for nc in self.get_ict_nc(node_cost):
            d_cost = nc[1]-current_cost
            new_p_cost = p_cost
            if d_cost > 0:
                new_p_cost = p_cost + d_cost
            if new_p_cost <= level_cost:
                self.branch_count += 1
                self.get_all_paths_with_cost_subrut(nc, level_cost, step=(step+1),
                                                    p_cost=new_p_cost, path=copy.deepcopy(path))

    def get_icts_neighbors(self, node, level_cost):
        try:
            return self.icts_neighbors[node]
        except:
            self.icts_neighbors[node] = []
            self.ict_nc[(node, level_cost)] = []
            self.ict_max_cost[node] = level_cost
            return []

    def get_ict_nc(self, node_cost):
        try:
            return self.ict_nc[node_cost]
        except:
            self.ict_nc[node_cost] = []
            if node_cost[1] == self.g_costs[node_cost[0]]:
                self.icts_neighbors[node_cost[0]] = []
                self.ict_max_cost[node_cost[0]] = self.g_costs[node_cost[0]]
            return []
