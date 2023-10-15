import time
import copy
from CBS.ct import CT, Constraint
from common.astar import AStar
from common.support import SolM
from common.collision_check import collision_check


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
        g_costs = []
        init_sol = []
        for i, ast in enumerate(self.as_list):
            ast.astar()
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))
            init_sol.append(ast.path_nodes)

        # upper bound
        self.upper_bound = (self.model.robot_count**2) * (self.model.nodes.count)

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

        # sol
        self.sol = SolM()
        self.curr_ict_cost = []

        # ICT
        self.ct = CT(init_sol)
        self.count = 0

    # cbs ----------------------------------------------------------------

    def cbs(self):

        succeeded = False
        while (len(self.ct.ct) > 0):

            # check proc time
            if (time.process_time() - self.start_time) > self.max_time:
                break

            # get ict node and update
            curr_ct_node = self.ct.get_ct_node()

            # collision check
            is_col, coll_list, coll_steps = collision_check(curr_ct_node.sols, first_collision=True, do_print=False)

            #
            if not is_col:
                succeeded = True
                break

            #
            new_ct_node_1, new_ct_node_2 = self.create_next_ct_node(curr_ct_node, coll_list, coll_steps)

            # low-level search

            # update ct list
            self.add_ct_node(new_ct, self.count)


        #
        if succeeded:
            print("mrpp: succeeded")
            self.sol.succeeded = True
            self.final_path(curr_ct_node.sol)
        else:
            print("mrpp: failed")

    def final_path(self, sol):
        self.sol.paths = sol

    def create_next_ct_node(self, curr_ct_node, coll_list, coll_steps):

        new_ct_node_1 = copy.deepcopy(curr_ct_node)
        new_ct_node_2 = copy.deepcopy(curr_ct_node)

        r_ind_0 = coll_list[0]
        r_ind_1 = coll_list[1]
        step_ = coll_steps[0],

        node_0 = curr_ct_node.paths[r_ind_1][step_]
        cons1 = Constraint(r_ind_0, step_, node_0)
        new_ct_node_1.constraints.append(cons1)

        node_1 = curr_ct_node.paths[r_ind_0][step_]
        cons2 = Constraint(r_ind_1, step_, node_1)
        new_ct_node_2.constraints.append(cons2)

        return new_ct_node_1, new_ct_node_2
