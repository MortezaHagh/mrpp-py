import time
import copy
from CBS.astar import AStar
from common.evaluate import Sol
from common.support import SolM
from collections import defaultdict
from CBS.ct import CT, Constraint
from common.evaluate_collision import find_collisions


class CBS:
    def __init__(self, model, setting_mrpp):

        # settings
        self.max_time = setting_mrpp["max_time"]

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        # initialize
        # print("initializing MRPP ... ")
        self.initialize()

        # solve_mrpp
        # print("starting MRPP")
        # print(" ---------------------- ")
        self.cbs()

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - self.start_time, 4)

    def initialize(self):

        # statistics
        self.n_closed = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0
        self.n_expanded_3 = 0
        self.n_final_open = 0
        self.n_unique = 0

        # Initialize Astars
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # run astars
        sols = []
        init_paths = []
        for i, ast in enumerate(self.as_list):
            ast.astar()
            init_paths.append(ast.path_nodes)
            s = Sol()
            s.nodes = ast.path_nodes
            sols.append(s)
            self.n_expanded_1 += ast.n_expanded_1
            self.n_expanded_2 += ast.n_expanded_2
            # g_costs.append(ast.get_g_cost(ast.model.robot.start_node))

        # upper bound
        self.upper_bound = (self.model.robot_count**2) * (self.model.nodes.count)

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

        # sol
        self.sol = SolM()
        self.curr_ict_cost = []

        # ICT
        self.ct = CT(init_paths)
        self.count = 0

    # cbs ----------------------------------------------------------------

    def cbs(self):

        succeeded = False
        while (len(self.ct.ct) > 0) and (not succeeded):

            # check proc time
            if (time.process_time() - self.start_time) > self.max_time:
                break

            # get ct node
            curr_ct_node = self.ct.get_ct_node()

            # collision check
            is_col, coll_list, coll_steps = find_collisions(curr_ct_node.sols, first_collision=True, do_print=False)
            if not is_col:
                succeeded = True
                break

            # next ct nodes
            new_ct_nodes, robot_inds = self.create_next_ct_node(curr_ct_node, coll_list, coll_steps)

            # # create pcat: probabilistic conflict avoidance table
            # # create dcat: deterministic conflict avoidance table

            # low-level search --------------------------------
            all_paths = curr_ct_node.paths
            # pcat = self.create_pcat(curr_ct_node.paths)

            i_ct_node = 0
            for ct_node, ind in zip(new_ct_nodes, robot_inds):
                dcat = self.create_dcat(ct_node.constraints)
                astaro = AStar(copy.copy(self.model), ind, all_paths, dcat)
                astaro.astar()
                new_ct_nodes[i_ct_node].update_ctnode_one_path(astaro.path_nodes, ind, astaro.sum_npcol)
                self.n_expanded_1 += astaro.n_expanded_1
                self.n_expanded_2 += astaro.n_expanded_2

                #
                is_col, coll_list, coll_steps = find_collisions(new_ct_nodes[i_ct_node].sols, first_collision=False, do_print=False)
                if not is_col:
                    succeeded = True
                    curr_ct_node = new_ct_nodes[i_ct_node]
                    break
                n_colls = [len(cl)-1 for cl in coll_list]
                sum_n_colls = sum(n_colls)
                new_ct_nodes[i_ct_node].update_sum_n_colls(sum_n_colls)
                i_ct_node += 1

            # update ct list
            self.ct.add_ct_node(new_ct_nodes)

        #
        if succeeded:
            print("mrpp: succeeded")
            self.sol.succeeded = True
            self.final_path(curr_ct_node.paths)
        else:
            print("mrpp: failed")

        # final_statistics
        self.final_statistics()

    def final_path(self, sol):
        self.sol.paths = sol

    def create_next_ct_node(self, curr_ct_node, coll_list, coll_steps):

        robot_inds = []
        new_ct_nodes = []
        new_ct_node_1 = copy.deepcopy(curr_ct_node)
        new_ct_node_2 = copy.deepcopy(curr_ct_node)

        r_ind_1 = coll_list[0][0]
        r_ind_2 = coll_list[0][1]
        step_ = coll_steps[0][0]

        step_1 = min(step_, len(curr_ct_node.paths[r_ind_2])-1)
        step_2 = min(step_, len(curr_ct_node.paths[r_ind_1])-1)

        # if step_1 == step_:
        node_1 = curr_ct_node.paths[r_ind_2][step_1]
        cons1 = Constraint(r_ind_1, step_, node_1)
        new_ct_node_1.constraints.append(cons1)
        robot_inds.append(r_ind_2)
        new_ct_nodes.append(new_ct_node_1)

        # if step_1 == step_:
        node_2 = curr_ct_node.paths[r_ind_1][step_2]
        cons2 = Constraint(r_ind_2, step_, node_2)
        new_ct_node_2.constraints.append(cons2)
        robot_inds.append(r_ind_1)
        new_ct_nodes.append(new_ct_node_2)

        return new_ct_nodes, robot_inds

    def create_pcat(self, paths):
        '''probabilistic conflict avoidance table
        '''

        #
        max_len = 0
        for p in paths:
            max_len = max(len(p), max_len)

        #
        pcat = [[] for i in range(max_len)]
        for path in paths:
            for i, p in enumerate(path):
                pcat[i].append(p)
        return pcat

    def create_dcat(self, constraints):
        '''deterministic conflict avoidance table
        '''

        dcat = defaultdict(set)
        for c in constraints:
            dcat[c.step].add(c.node)
        return dcat

    def final_statistics(self):
        self.n_opened = self.ct.count
        # self.n_expanded_1
        # self.n_expanded_2
