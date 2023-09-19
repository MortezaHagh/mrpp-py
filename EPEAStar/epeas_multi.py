import time
import copy
import itertools
import numpy as np
from common.astar import AStar
from common.support import SolM
from common.plottingM import Plotter
from heapq import heappush, heappop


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
        self.expanded = False


class EPEAstarMulti:
    def __init__(self, model, setting_mrpp):

        # statistics
        self.n_closed = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0
        self.n_expanded_3 = 0
        self.n_final_open = 0
        self.n_unique = 0

        # setting
        self.do_plot = False  # True False
        self.rc_coeff = setting_mrpp["rc_coeff"]
        self.op_method = setting_mrpp["op_method"]
        self.after_reached = setting_mrpp["after_reached"]
        self.k2 = setting_mrpp["k2"]

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        # initialize
        print("initializing MRPP ... ")
        self.initialize()

        # start process time
        self.end_time = 0
        start_time = time.process_time()

        # EPEAstar Multi
        print("starting MRPP")
        print(" ---------------------- ")
        self.epeastar_multi()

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
        top_nodej.p_hasho = top_nodej.hasho
        top_nodej.reached_i = []
        top_nodej.reached_c = [0 for i in range(self.model.robot_count)]
        self.top_nodej = top_nodej

        # heap_open *****************************************************************************
        self.counter = 0

        if self.op_method == "fc":
            self.heap_open = [((top_nodej.f_cost, self.k2*self.counter), top_nodej)]
        elif self.op_method == "fr":
            self.heap_open = [((top_nodej.f_cost, np.random.rand()), top_nodej)]
        elif self.op_method == "fpc":
            self.heap_open = [((top_nodej.f_cost, top_nodej.p_cost, self.k2*self.counter), top_nodej)]
        elif self.op_method == "fhc":
            self.heap_open = [((top_nodej.f_cost, -top_nodej.p_cost, self.k2*self.counter), top_nodej)]
        elif self.op_method == "fpr":
            self.heap_open = [((top_nodej.f_cost, top_nodej.p_cost, np.random.rand()), top_nodej)]
        elif self.op_method == "fhr":
            self.heap_open = [((top_nodej.f_cost, -top_nodej.p_cost, np.random.rand()), top_nodej)]

        # *********************************************************************************************

        # all - closed
        self.all = []
        self.all_hashs = []
        self.closed_hashs = []
        self.all.append(self.top_nodej)
        self.all_hashs.append(self.top_nodej.hasho)

        self.all_neighbors = []
        self.all_neighbors.append([])

    # ---------------------------------------------------------------
    # ---------------------------------------------------------------

    def epeastar_multi(self):
        flag = True
        success = False

        while flag:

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

        print(" ---------------------- ")

        # final sol and path
        self.sol = SolM()
        if success:
            print("mrpp: succeeded")
            self.final_path()
            self.n_final_open = len(self.heap_open)
            self.n_closed = len(self.closed_hashs)
        else:
            print("mrpp: failed")

    # ---------------------------------------------------------------
    # ---------------------------------------------------------------

    def select_top_node(self):
        c, top_node = heappop(self.heap_open)
        self.top_nodej = top_node
        self.closed_hashs.append(top_node.hasho)
        self.n_closed += 1
        return True

    # ---------------------------------------------------------------

    def expand(self):

        #
        FN = np.inf
        ind_topnodej = self.all_hashs.index(self.top_nodej.hasho)

        if self.top_nodej.expanded:
            pass
        else:
            # save all successors and sort
            final_neoghbors = []
            self.top_nodej.expanded = True

            # neighbors
            neighbors = [[neigh.node for neigh in self.model.neighbors[nodej]] for nodej in self.top_nodej.node]
            costs = [[self.as_list[i].get_g_cost(n.node) for n in self.model.neighbors[nodej]]
                     for i, nodej in enumerate(self.top_nodej.node)]

            # add stop moves
            for i, node in enumerate(self.top_nodej.node):
                neighbors[i].append(node)
                costs[i].append(self.as_list[i].get_g_cost(node))

            # create products
            neighbors = list(itertools.product(*neighbors))
            costs = list(itertools.product(*costs))
            neighborsf = []
            costsf = []

            # remove collisions
            for i, neigh in enumerate(neighbors):
                if len(set(neigh)) == self.model.robot_count:
                    neighborsf.append(neigh)
                    costsf.append(costs[i])
            costsf = [sum(c) for c in costsf]

            # # # expand
            for i in range(len(costsf)):
                neigh_hash = hash(tuple(neighborsf[i]))

                # check closed
                if neigh_hash in self.closed_hashs:
                    continue

                # remove node itself from neighbors
                if neigh_hash == self.top_nodej.hasho:
                    continue

                # check number of reached robots
                reached1 = set([j for j in self.robots_v if neighborsf[i][j] == self.goal_nodes[j]])
                reached2 = set([j for j in self.robots_v if self.top_nodej.node[j] == self.goal_nodes[j]])
                reached_i = list(reached1.intersection(reached2))
                n_reached = len(reached_i)

                if self.after_reached:
                    c_exit = 0
                    reached_c = self.top_nodej.reached_c[:]
                    for r in self.top_nodej.reached_i:
                        if not r in reached_i:
                            c_exit += reached_c[r]
                            reached_c[r] = 0

                    for r in reached_i:
                        reached_c[r] += 1
                else:
                    c_exit = 0
                    reached_c = []

                # new nodej
                new_nodej = JTopNode()
                new_nodej.node = list(neighborsf[i])
                new_nodej.hasho = neigh_hash
                new_nodej.p_hasho = self.top_nodej.hasho
                new_nodej.p_node = self.top_nodej.node
                new_nodej.p_cost = self.top_nodej.p_cost + (self.model.robot_count - n_reached + c_exit)*self.rc_coeff
                new_nodej.f_cost = costsf[i] + new_nodej.p_cost
                new_nodej.reached_i = reached_i[:]
                new_nodej.reached_c = reached_c[:]

                # is_collide = False
                self.n_expanded_1 += 1
                [is_collide, robots_st] = self.check_coll(new_nodej)
                if (not is_collide):
                    self.n_expanded_2 += 1
                    heappush(final_neoghbors, (new_nodej.f_cost, i, new_nodej))
            #
            self.all_neighbors[ind_topnodej] = final_neoghbors

        # expand based on f_cost and update all_neighbors
        n_neighbors = len(self.all_neighbors[ind_topnodej])
        cost, i, nodej = heappop(self.all_neighbors[ind_topnodej])
        i_neighbors = 1
        while i_neighbors < n_neighbors:
            if cost == self.top_nodej.f_cost:
                self.n_expanded_3 += 1
                self.update_open(nodej)
                cost, i, nodej = heappop(self.all_neighbors[ind_topnodej])
                i_neighbors += 1
            else:
                FN = cost
                self.all_neighbors[ind_topnodej].insert(0, (cost, i, nodej))
                break

        if i_neighbors == n_neighbors:
            FN = np.inf

        # update top_nodej cost or add to closed
        if FN is not np.inf:
            self.n_reopened += 1
            self.counter += 1
            self.top_nodej.f_cost = FN
            self.add_open(self.top_nodej, self.counter, k2=self.k2)
        else:
            self.closed_hashs.append(self.top_nodej.hasho)
            self.n_closed += 1

    # ---------------------------------------------------------------

    def update_open(self, new_nodej):

        try:
            ind = self.all_hashs.index(new_nodej.hasho)
        except:
            ind = -1

        add_flag = False
        if ind > -1:
            if new_nodej.f_cost < self.all[ind].f_cost:
                self.all[ind] = new_nodej
                # self.all[ind].f_cost = new_nodej.f_cost
                # self.all[ind].p_hasho = new_nodej.p_hasho
                # self.all[ind].p_node = new_nodej.p_node
                self.n_reopened += 1
                add_flag = True
        else:
            self.n_unique += 1
            self.all.append(new_nodej)
            self.all_hashs.append(new_nodej.hasho)
            self.all_neighbors.append([])
            add_flag = True

        if add_flag:
            self.counter += 1
            self.add_open(new_nodej, self.counter, k2=self.k2)

    def check_coll(self, candid_neigh):
        robots = []
        robots_st = set()
        is_collide = False

        # collision type 1 & 2
        nodej = candid_neigh.node
        p_nodej = candid_neigh.p_node
        p_n = [[p_nodej[i], nodej[i]] for i in range(self.model.robot_count)]  # [p_node node]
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

    def add_open(self, nodej, counter, k2=1):
        self.n_opened += 1
        if self.op_method == "fc":
            heappush(self.heap_open, ((nodej.f_cost, k2*counter), nodej))
        elif self.op_method == "fr":
            heappush(self.heap_open, ((nodej.f_cost, np.random.rand()), nodej))
        elif self.op_method == "fpc":
            heappush(self.heap_open, ((nodej.f_cost, nodej.p_cost, k2*counter), nodej))
        elif self.op_method == "fhc":
            heappush(self.heap_open, ((nodej.f_cost, -nodej.p_cost, k2*counter), nodej))
        elif self.op_method == "fpr":
            heappush(self.heap_open, ((nodej.f_cost, nodej.p_cost, np.random.rand()), nodej))
        elif self.op_method == "fhr":
            heappush(self.heap_open, ((nodej.f_cost, -nodej.p_cost, np.random.rand()), nodej))

    # ---------------------------------------------------------------

    def final_path(self):
        pathsj = []
        path = self.top_nodej.node
        p_hasho = self.top_nodej.p_hasho
        while not set(path) == set(self.start_nodes):
            pathsj.append(path)
            p_ind = self.all_hashs.index(p_hasho)
            path = self.all[p_ind].node
            new_p_hasho = self.all[p_ind].p_hasho
            if new_p_hasho == p_hasho:
                break
            p_hasho = new_p_hasho

        pathsj.append(self.start_nodes)
        pathsj.reverse()

        paths = []
        for i in range(self.model.robot_count):
            paths.append([p[i] for p in pathsj])

        self.sol.paths = paths
