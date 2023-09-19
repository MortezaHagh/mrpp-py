import time
import copy
import itertools
import numpy as np
from astar_3 import AStar
from support import SolM
from common.plottingM import Plotter
from heapq import heappush, heappop


class JTopNode(object):
    def __init__(self):
        self.hasho = None
        self.p_hasho = None
        self.node = []
        self.p_node = []
        self.col_set = set()
        self.p_cost = 0
        self.f_cost = np.inf
        self.reached_i = []
        self.reached_c = []


class Mstar:
    def __init__(self, model, setting_mrpp):

        # statistics
        self.n_closed = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0
        self.n_final_open = 0
        self.n_unique = 0

        # setting *************************************************************************
        self.do_plot = False  # True False
        self.rc_coeff = setting_mrpp["rc_coeff"]
        self.op_method = setting_mrpp["op_method"]
        self.increase_cost = setting_mrpp["increase_cost"]
        self.after_reached = setting_mrpp["after_reached"]
        self.k2 = setting_mrpp["k2"]
        self.do_caop = setting_mrpp["do_caop"]
        self.do_cag = setting_mrpp["do_cag"]
        # **********************************************************************************

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        # initialize
        print("initializing MRPP ... ")
        self.initialize()

        # start process time
        self.end_time = 0
        start_time = time.process_time()

        # MRPP
        print("starting MRPP")
        print(" ----------------- ")
        self.mstar()

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - start_time, 4)

    # ---------------------------------------------------------------

    def initialize(self):

        # plot
        if self.do_plot:
            plot_dyno = False  # False True
            self.plotter = Plotter(self.model, plot_dyno)

        # Initialize Astars
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # run astars
        g_costs = []
        for ast in self.as_list:
            ast.astar()
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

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

        # heap_open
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
        elif self.op_method == "new":
            self.heap_open = [((top_nodej.f_cost, 0, top_nodej.p_cost, np.random.rand()), top_nodej)]

        # all - closed
        self.all = []
        self.all_hashs = []
        self.closed_hashs = []
        self.all.append(self.top_nodej)
        self.all_hashs.append(self.top_nodej.hasho)

        self.eval_col_paths = []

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

            if self.do_caop:
                # check other best paths and add to open
                if (self.eval_opt_paths()):
                    success = True
                    break

                if self.do_cag:
                    # eval collision at goal
                    while len(self.eval_col_paths) > 0:
                        self.eval_col_nodej = self.eval_col_paths.pop()
                        if (self.eval_opt_paths(mode=1)):
                            success = True
                            break
                    if success:
                        break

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
        c, top_node = heappop(self.heap_open)
        self.top_nodej = top_node
        self.closed_hashs.append(top_node.hasho)
        self.n_closed += 1
        return True

    # ********************************************************************

    def expand(self):

        # init
        costs = []
        candids = []
        successors = []
        coll_set = self.top_nodej.col_set
        is_coll = not len(coll_set) == 0
        col_node = [0 for i in range(self.model.robot_count)]

        for i in self.robots_v:
            node = self.top_nodej.node[i]
            succs, succ_costs, other_succs = self.as_list[i].get_parent_node(node)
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
                costs.append(new_costs)

        # candids and costs
        successors_hash = hash(tuple(successors))
        candids = list(itertools.product(*candids))
        candids = [list(c) for c in candids]
        costsl = list(itertools.product(*costs))
        costs = [sum(c) for c in costsl]

        # # # filter - check collision - back_propagate - update open # # #

        # filter
        do_coll = False
        for i in range(len(costs)):
            candid_hash = hash(tuple(candids[i]))

            # check if nodej is in closed list
            if candid_hash in self.closed_hashs:
                continue

            if is_coll:
                # check feasibiliy
                if not len(set(candids[i])) == self.model.robot_count:
                    continue

                # remove node itself and optimum node from candids
                if candid_hash == self.top_nodej.hasho or candid_hash == successors_hash:  # or col_node == candids[i]:
                    continue

            # check number of reached robots
            reached1 = set([j for j in self.robots_v if candids[i][j] == self.goal_nodes[j]])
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
            self.n_expanded_1 += 1
            new_nodej = JTopNode()
            new_nodej.node = candids[i]
            new_nodej.hasho = candid_hash
            new_nodej.p_hasho = self.top_nodej.hasho
            new_nodej.p_node = self.top_nodej.node
            new_nodej.p_cost = self.top_nodej.p_cost + (self.model.robot_count - n_reached + c_exit)*self.rc_coeff
            new_nodej.f_cost = costs[i] + new_nodej.p_cost
            new_nodej.reached_i = reached_i[:]
            new_nodej.reached_c = reached_c[:]

            # check collision
            [do_coll, coll_set] = self.check_coll(new_nodej)
            if do_coll:
                new_nodej.col_set = coll_set

                # back_propagate
                print("coll_set: ", coll_set)
                self.propagate_coll(coll_set, new_nodej)

                if self.do_cag:
                    # check collision at goal
                    self.eval_coll_at_goal(new_nodej)

            else:
                self.n_expanded_2 += 1
                # update open
                self.update_open(new_nodej)

    # ---------------------------------------------------------------

    def update_open(self, new_nodej):

        # if node expanded before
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

        ph = nodej.p_hasho
        iph = self.all_hashs.index(ph)
        p_coll_set = self.all[iph].col_set  # p_node col set
        while not coll_set.issubset(p_coll_set):
            coll_set = coll_set.union(p_coll_set)
            self.all[iph].col_set = coll_set
            self.counter += 1
            if self.increase_cost:
                self.all[iph].f_cost += (self.model.robot_count - len(self.all[iph].reached_i))
            self.add_open(self.all[iph], self.counter, k2=self.k2)
            self.n_reopened += 1
            newph = self.all[iph].p_hasho
            if newph == ph:
                break
            ph = newph
            iph = self.all_hashs.index(ph)
            p_coll_set = self.all[iph].col_set

    def add_open(self, nodej, counter, k2=1, n=0):
        self.n_opened += 1
        nrand = np.random.rand()
        nm = 1

        if self.op_method == "fc":
            heappush(self.heap_open, ((nodej.f_cost, k2*counter), nodej))
        elif self.op_method == "fr":
            heappush(self.heap_open, ((nodej.f_cost, nrand), nodej))
        elif self.op_method == "fpc":
            heappush(self.heap_open, ((nodej.f_cost, nodej.p_cost, k2*counter), nodej))
        elif self.op_method == "fhc":
            heappush(self.heap_open, ((nodej.f_cost, -nodej.p_cost, k2*counter), nodej))
        elif self.op_method == "fpr":
            heappush(self.heap_open, ((nodej.f_cost, nodej.p_cost, nrand), nodej))
        elif self.op_method == "fhr":
            heappush(self.heap_open, ((nodej.f_cost, -nodej.p_cost, nrand), nodej))
        elif self.op_method == "new":
            heappush(self.heap_open, ((nodej.f_cost, nm, -nodej.p_cost, nrand), nodej))

    # ---------------------------------------------------------------

    def final_path(self):
        pathsj = []
        path = self.top_nodej.node
        p_hasho = self.top_nodej.p_hasho
        while not path == self.start_nodes:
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

    # ----------------------------------------------------------------

    def eval_opt_paths(self, mode=0):

        if mode == 0:
            # if len(self.top_nodej.col_set) > 0:
            #     return False
            # else:
            top_nodej = copy.deepcopy(self.top_nodej)
        elif mode == 1:
            top_nodej = copy.deepcopy(self.eval_col_nodej)

        # all optimal paths
        op_all = []
        cost_all = []
        for i in self.robots_v:
            all_path_nodes, all_path_costs = self.as_list[i].all_paths(top_nodej.node[i])
            op_all.append(all_path_nodes)
            cost_all.append(all_path_costs)
        all_pathj_comb = list(itertools.product(*op_all))
        all_costj_comb = list(itertools.product(*cost_all))

        # check feasible solution and update open
        for apcj in range(len(all_pathj_comb)):
            c_pathj = copy.deepcopy(all_pathj_comb[apcj])
            c_costj = copy.deepcopy(all_costj_comb[apcj])

            # nodj 1 - start
            t_cost = 0
            t_node = []
            n_reached = 0
            flag_succ1 = True
            reached_i = []
            reached_c = [0 for nr in self.robots_v]

            jnodes = []
            jnodes.append(top_nodej)
            p_hasho = top_nodej.hasho
            p_cost = top_nodej.p_cost

            robot_ind = -1
            for pj, cj in zip(c_pathj, c_costj):
                robot_ind += 1
                if len(pj) > 1:
                    n = pj.pop(0)
                    t_cost += cj.pop(0)
                else:  # robot at goal
                    n = pj[0]
                    reached_i.append(robot_ind)
                    reached_c[robot_ind] += 1

                t_node.append(n)

            # find new paths till goal
            while t_node != self.goal_nodes:
                succ_nodes = []
                succ_costs = 0
                robot_ind = -1
                for pj, cj in zip(c_pathj, c_costj):
                    robot_ind += 1
                    if len(pj) > 1:
                        n = pj.pop(0)
                        succ_costs += cj.pop(0)
                    else:  # robot at goal
                        n = pj[0]
                        n_reached += 1
                        reached_i.append(robot_ind)
                        reached_c[robot_ind] += 1
                    succ_nodes.append(n)

                # generate new nodej
                self.n_expanded_1 += 1
                new_nodej = JTopNode()
                new_nodej.node = succ_nodes
                new_nodej.p_node = t_node
                [do_coll, coll_set] = self.check_coll(new_nodej)
                if do_coll:
                    flag_succ1 = False
                    break
                else:
                    self.n_expanded_2 += 1
                    new_nodej.hasho = hash(tuple(new_nodej.node))
                    new_nodej.p_hasho = p_hasho
                    p_hasho = new_nodej.hasho
                    new_nodej.p_cost = p_cost + self.model.robot_count - n_reached
                    p_cost = new_nodej.p_cost
                    new_nodej.f_cost = p_cost + succ_costs
                    new_nodej.reached_c = reached_c
                    new_nodej.reached_i = reached_i

                    t_node = succ_nodes
                    jnodes.append(new_nodej)

                    # update open and all
                    if new_nodej.hasho not in self.all_hashs:
                        self.counter += 1
                        self.all.append(new_nodej)
                        self.all_hashs.append(new_nodej.hasho)
                        self.add_open(new_nodej, self.counter, k2=self.k2)

            # if feasible path is found
            if flag_succ1:
                self.top_nodej = self.all[-1]
                return True

        return False

    # ----------------------------------------------------------------

    def eval_coll_at_goal(self, inp_nodej):
        nodej = copy.deepcopy(inp_nodej)
        if len(nodej.col_set) == 0:
            return False

        flag_succ = False
        col_set = copy.deepcopy(nodej.col_set)

        # check collision between two robots at goal
        if len(col_set) == 2:
            l = [i for i in list(col_set) if nodej.node[i] == self.goal_nodes[i]]
            if len(l) == 1:
                g_r = l[0]  # robot one at goal
                g_node = self.goal_nodes[g_r]
                col_set.remove(g_r)
                c_r = col_set.pop()  # colliding robot
                c_node = nodej.p_node[c_r]

                # find other neighbors of the colliding robot
                c_r_neighbors = self.model.neighbors[c_node]
                c_r_neighbors_nodes = [n.node for n in c_r_neighbors if n.node not in nodej.node]
                if len(c_r_neighbors_nodes) == 0:
                    return False
                c_r_neighbors_costs = [self.as_list[c_r].get_g_cost(n) for n in c_r_neighbors_nodes]
                sort_inds = np.argsort(c_r_neighbors_costs)

                # check other neghbors
                for si in sort_inds:
                    min_node = c_r_neighbors_nodes[si]
                    min_cost = c_r_neighbors_costs[si]
                    orig_cost = self.as_list[c_r].get_g_cost(g_node)

                    # create nodej and check feasibility
                    self.n_expanded_1 += 1
                    new_nodej = copy.deepcopy(nodej)
                    new_nodej.node[c_r] = min_node
                    new_nodej.hasho = hash(tuple(new_nodej.node))
                    new_nodej.p_node = nodej.p_node
                    new_nodej.f_cost = new_nodej.f_cost + min_cost - orig_cost
                    new_nodej.col_set = set()
                    self.goal_coll_nodej = new_nodej

                    [do_coll, coll_set] = self.check_coll(new_nodej)
                    if len(coll_set) > 0:
                        continue
                    else:
                        self.n_expanded_2 += 1
                        flag_succ = True
                        self.eval_col_paths.append(copy.deepcopy(new_nodej))
                        if new_nodej.hasho not in self.all_hashs:
                            self.counter += 1
                            self.all.append(new_nodej)
                            self.all_hashs.append(new_nodej.hasho)
                            self.add_open(new_nodej, self.counter, k2=self.k2)  # to check

        if not flag_succ:
            return False
