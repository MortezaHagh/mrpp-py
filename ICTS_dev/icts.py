import time
import copy
import itertools
from ICTS_dev.ict import ICT
from common.support import SolM
from ICTS_dev.astar_icts import AStar
from common.evaluate_collision import EvaluateCollisions


class ICTS:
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
        self.icts()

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

        # all (n) optimal paths
        all_opt_paths = [None for i in self.robots_v]
        all_opt_costs = [None for i in self.robots_v]

        # run astars
        g_costs = []
        for i, ast in enumerate(self.as_list):
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))
            ast.init_ict()
            all_opt_paths[i], all_opt_costs[i] = (ast.get_all_opt_paths(ast.model.robot.start_node))

        # upper bound
        self.upper_bound = (self.model.robot_count**2) * (self.model.nodes.count)

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

        # sol
        self.sol = SolM()
        self.curr_ict_cost = []

        # ICT
        self.ict = ICT(g_costs)

    # icts ----------------------------------------------------------------

    def icts(self):

        succeeded = False
        while (len(self.ict.open) > 0):

            # check proc time
            if (time.process_time() - self.start_time) > self.max_time:
                break

            # get ict node and update
            paths = []
            paths_inds = []
            current_ict_node = self.ict.get_ict_node()

            # create paths
            for r in self.robots_v:
                path_r = self.as_list[r].get_all_paths_with_cost(level_cost=current_ict_node.path_costs[r])
                paths.append(path_r)
                paths_inds.append(list(range(len(path_r))))

            # path products - check collision
            all_paths_inds = list(itertools.product(*paths_inds))
            for inds in all_paths_inds:
                current_paths = [paths[i][inds_i] for i, inds_i in enumerate(inds)]
                eval = EvaluateCollisions(self.model, current_paths, first_collision=True)
                if not eval.is_col:
                    succeeded = True
                    break

            #
            if succeeded:
                break

        #
        if succeeded:
            print("mrpp: succeeded")
            self.sol.succeeded = True
            self.final_path(current_paths)
        else:
            print("mrpp: failed")

    def final_path(self, paths):
        self.sol.paths = paths
