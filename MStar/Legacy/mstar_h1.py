import time
import copy
import itertools
import numpy as np
from common.astar import AStar
from common.support import SolM, JOpen
from common.plottingM import Plotter
from heapq import heappush, heappop, _siftup


class JTopNode(object):
    def __init__(self):
        self.ind = 0
        self.p_ind = 0
        self.node = []
        self.p_node = []
        self.p_cost = 0
        self.f_cost = np.inf
        self.hasho = None
        self.is_open = True
        self.col_set = set()


class Mstar:
    def __init__(self, model):

        # statistics
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded = 0
        self.n_final_open = 0
        self.n_unique = 0

        # setting
        self.do_plot = False  # True False
        self.rc_coeff = setting_mrpp["rc_coeff"]

        # model
        self.model = model

        # initialize
        print("initializing MRPP ... ")
        self.initialize()

        # start process time
        self.end_time = 0
        start_time = time.process_time()

        # MRPP
        print("starting MRPP")
        print("-----------------")
        self.mstar()

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - start_time, 4)

    # ---------------------------------------------------------------

    def initialize(self):

        # 
        self.n_reached = 0

        # plot
        if self.do_plot:
            plot_dyno = False  # False True
            self.plotter = Plotter(self.model, plot_dyno)

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

        # Initialize Astars
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # run astars
        g_costs = []
        for ast in self.as_list:
            ast.astar()
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))

        # starts - goals
        self.goal_nodes = [r.goal_node for r in self.model.robots]
        self.start_nodes = [r.start_node for r in self.model.robots]

        # plot
        if self.do_plot:
            self.plotter.update1(self.start_nodes)

        # start node - top nodej
        top_nodej = JTopNode()
        top_nodej.p_cost = 0
        top_nodej.f_cost = sum(g_costs)
        top_nodej.node = self.start_nodes
        top_nodej.p_node = self.start_nodes
        top_nodej.hasho = hash(tuple(top_nodej.node))
        self.top_nodej = top_nodej

        # add first node to open
        self.open = JOpen()
        self.open.count = 1
        self.open.list.append(top_nodej)
        self.open.hashs.append(top_nodej.hasho)

        # heap_open
        # self.counter = 0
        self.k1 = -1
        # self.k2 = -1
        self.heap_open = [(top_nodej.f_cost, self.k1*top_nodej.p_cost, top_nodej.ind)]
        # self.heap_open = [((top_nodej.f_cost, self.k1*top_nodej.p_cost, self.k2*top_nodej.n), top_nodej.ind)]

    # ---------------------------------------------------------------
    # ---------------------------------------------------------------

    def mstar(self):
        step = -1
        flag = True
        success = False

        while flag:
            step = step + 1

            # select top node
            flag = self.select_top_node()

            # plot
            if self.do_plot:
                self.plotter.update2(self.top_nodej.node)

            # check goal
            if self.top_nodej.node == self.goal_nodes:
                success = True
                break

            # expand
            self.expand()

        print(" ----------------- ")

        # final sol and path
        self.sol = SolM()
        if success:
            print("mstar: succeeded")
            self.final_path()
            self.n_final_open = len(self.heap_open)
            self.n_closed = len(self.closed_hashs)
        else:
            print("mstar: failed")

    # ---------------------------------------------------------------
    # ---------------------------------------------------------------

    def select_top_node(self):

        i = 0
        min_ind = self.heap_open[i][2]
        # min_ind = self.heap_open[i][1]
        while not self.open.list[min_ind].is_open:
            i += 1
            min_ind = self.heap_open[i][2]

        # inds = [op.ind for op in self.open.list if op.is_open]
        # if len(inds) == 0:
        #     return False
        # # costsg = [self.open.list[ind].g_cost for ind in inds]
        # costsf = [self.open.list[ind].f_cost for ind in inds]

        # m0
        # min_ind = np.argmin(costsf)

        # # m1
        # n = len(costsf)
        # rnd = list(np.random.random(n))
        # costs = [rnd, costsf]
        # sorted_inds = np.lexsort(costs)
        # min_ind = sorted_inds[0]

        # # m2
        # costs = [costsf, costsg]
        # sorted_inds = np.lexsort(costs)
        # min_ind = sorted_inds[0]

        # min_ind = inds[min_ind]

        self.top_nodej = self.open.list[min_ind]
        self.open.list[min_ind].is_open = False
        return True

    # ********************************************************************

    def expand(self):

        # init
        costs = []
        candids = []
        successors = []
        coll_set = self.top_nodej.col_set
        is_coll = not len(coll_set) == 0
        all_robots = [i for i in range(self.model.robot_count)]
        col_node = [0 for i in range(self.model.robot_count)]

        for i in all_robots:
            node = self.top_nodej.node[i]
            succs = self.as_list[i].get_parent_node(node)
            successors.append(succs)

            if i not in coll_set:
                col_node[i] = succs
                candids.append([succs])
                costs.append([self.as_list[i].get_g_cost(succs)])
            else:
                neighbors = [neigh.node for neigh in self.model.neighbors[node]]
                neighbors.append(node)
                col_node[i] = node

                candids.append(neighbors)
                new_costs = [self.as_list[i].get_g_cost(n) for n in neighbors]
                # new_costs[-1] += 2  # add extra cost for staying in place #**
                costs.append(new_costs)

        # candids and costs
        successors_hash = hash(tuple(successors))
        candids = list(itertools.product(*candids))
        candids = [list(c) for c in candids]
        costs = list(itertools.product(*costs))
        costs = [sum(c) for c in costs]

        # # # check collision - back_propagate - update open # # #
        for i in range(len(costs)):
            candid_hash = hash(tuple(candids[i]))

            if is_coll:
                # check feasibiliy
                if not len(set(candids[i])) == self.model.robot_count:
                    continue

                # remove node itself and optimum node from candids
                if candid_hash == self.top_nodej.hasho or candid_hash == successors_hash or col_node == candids[i]:
                    continue

            # check number of reached robots
            reached1 = set(self.goal_nodes).intersection(set(candids[i]))
            reached2 = set(self.goal_nodes).intersection(set(self.top_nodej.node))
            self.n_reached = len(reached1.intersection(reached2))

            # new nodej
            # self.counter += 1
            self.n_expanded += 1
            new_nodej = JTopNode()
            new_nodej.node = candids[i]
            new_nodej.hasho = candid_hash
            new_nodej.p_node = self.top_nodej.node
            new_nodej.ind = self.open.count
            new_nodej.p_ind = self.top_nodej.ind
            new_nodej.p_cost = self.top_nodej.p_cost + (self.model.robot_count-self.n_reached)*self.rc_coeff
            new_nodej.f_cost = costs[i] + new_nodej.p_cost
            # new_nodej.n = self.counter

            # check collision
            [do_coll, coll_set] = self.check_coll(new_nodej)
            if do_coll:
                # new_nodej.is_open = False
                # new_nodej.f_cost = np.inf
                new_nodej.col_set = set(list(range(self.model.robot_count)))

                # back_propagate
                print("coll_set: ", coll_set)
                self.propagate_coll(coll_set, new_nodej)

            else:
                # update open
                self.update_open(new_nodej)

    # ---------------------------------------------------------------

    def update_open(self, new_nodej):

        try:
            ind = self.open.hashs.index(new_nodej.hasho)
        except:
            ind = -1

        if ind > -1:
            if self.open.list[ind].is_open:
                if new_nodej.f_cost < self.open.list[ind].f_cost:
                    indh = self.heap_open.index(
                        (self.open.list[ind].f_cost, self.k1*self.open.list[ind].p_cost, self.open.list[ind].ind))
                    # indh = self.heap_open.index(((self.open.list[ind].f_cost, self.k1*self.open.list[ind].p_cost, self.k2*self.open.list[ind].n), ind))
                    self.open.list[ind] = new_nodej
                    self.open.list[ind].ind = ind
                    self.heap_open[indh] = (new_nodej.f_cost, self.k1*new_nodej.p_cost, ind)
                    # self.heap_open[indh] = ((new_nodej.f_cost, self.k1*new_nodej.p_cost, self.k2*new_nodej.n), ind)
                    _siftup(self.heap_open, indh)
                    self.n_opened += 1
                    self.n_reopened += 1
        else:
            self.n_opened += 1
            new_nodej.ind = self.open.count
            self.open.hashs.append(new_nodej.hasho)
            self.open.list.append(new_nodej)
            self.open.count = self.open.count + 1
            heappush(self.heap_open, (new_nodej.f_cost, self.k1*new_nodej.p_cost, new_nodej.ind))
            # heappush(self.heap_open, ((new_nodej.f_cost, self.k1*new_nodej.p_cost, self.k2*new_nodej.n), new_nodej.ind))

    def check_coll(self, candid_neigh):
        robots = []
        robots_st = set()
        is_collide = False

        # collision type 1 & 2
        nodej = candid_neigh.node
        p_nodej = candid_neigh.p_node
        p_n = [[p_nodej[i], nodej[i]]
               for i in range(self.model.robot_count)]  # [p_node node]
        p_n_r = [p_n_i[::-1] for p_n_i in p_n]  # [node p_node]
        for i in range(self.model.robot_count):
            for j in range(i+1, self.model.robot_count):
                if p_n[i] == p_n_r[j]:    # collision type 2
                    robots.append([i, j])
                    robots_st = robots_st.union(set([i, j]))
                elif nodej[i] == nodej[j]:    # collision type 1
                    robots.append([i, j])
                    robots_st = robots_st.union(set([i, j]))
        if robots != []:
            is_collide = True
        return [is_collide, robots_st]

    # ---------------------------------------------------------------

    def propagate_coll(self, coll_set, nodej):
        if len(coll_set) == 0:
            return
        ind = nodej.p_ind
        p_coll_set = self.open.list[ind].col_set  # p_node col set
        while not coll_set.issubset(p_coll_set):
            coll_set = coll_set.union(p_coll_set)
            self.open.list[ind].col_set = coll_set
            self.open.list[ind].is_open = True
            ind = self.open.list[ind].p_ind
            p_coll_set = self.open.list[ind].col_set
            self.n_reopened += 1
            self.n_opened += 1

    # ---------------------------------------------------------------

    def final_path(self):
        pathsj = []
        path = self.top_nodej.node
        p_ind = self.top_nodej.p_ind
        while not set(path) == set(self.start_nodes):
            pathsj.append(path)
            path = self.open.list[p_ind].node
            p_ind = self.open.list[p_ind].p_ind

        pathsj.append(self.start_nodes)
        pathsj.reverse()

        paths = []
        for i in range(self.model.robot_count):
            paths.append([p[i] for p in pathsj])

        self.sol.paths = paths
