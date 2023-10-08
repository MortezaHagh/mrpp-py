import time
import copy
from ICTSB.ict import ICT
from ICTSB.mdd import MDD
from common.support import SolM
from common.astar_2 import AStar
# from common.evaluate_collision import EvaluateCollisions


class ICTS:
    def __init__(self, model, setting_mrpp):

        #
        self.mdd_dict = {}

        # statistics
        self.n_closed = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0
        self.n_expanded_3 = 0
        self.n_final_open = 0
        self.n_unique = 0

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        # initialize
        print("initializing MRPP ... ")
        self.initialize()

        # solve_mrpp
        print("starting MRPP")
        print(" ---------------------- ")
        self.icts()

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - self.start_time, 4)

    def initialize(self):

        # Initialize Astars
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # run astars
        g_costs = []
        for i, ast in enumerate(self.as_list):
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

        # starts - goals
        self.goal_nodes = [r.goal_node for r in self.model.robots]
        self.start_nodes = [r.start_node for r in self.model.robots]

        # sol
        self.sol = SolM()

        # ICT
        self.ict = ICT(g_costs)

    # icts ----------------------------------------------------------------

    def icts(self):

        succeeded = False
        while (len(self.ict.open) > 0):

            # get ict node and update
            curr_ict_node = self.ict.get_ict_node()
            curr_ict_cost = curr_ict_node.path_costs[:]

            # check upper bound
            # todo

            # find path with cost
            succeeded, paths = self.find_path_by_cost(curr_ict_cost)

            paths = []

            #
            if succeeded:
                break
            else:
                self.n_expanded_1 += 1

        #
        if succeeded:
            print("mrpp: succeeded")
            self.final_path(paths)
            # self.n_final_open =
            # self.n_closed =
        else:
            print("mrpp: failed")

    # ----------------------------------------------------------------

    def find_path_by_cost(self, curr_ict_cost):
        succeeded = False
        curr_mdd_list = []
        for i, c in enumerate(curr_ict_cost):
            key = (i, c)
            if key not in self.mdd_dict:
                prev_key = (i, c-1)
                if prev_key in self.mdd_dict:
                    prev_mdd = self.mdd_dict[prev_key]
                    curr_mdd = MDD(model=self.model, id=i, depth=c, prev_mdd=prev_mdd)
                else:
                    curr_mdd = MDD(model=self.model, id=i, depth=c, prev_mdd=None)
                self.mdd_dict[key] = curr_mdd
            else:
                curr_mdd = self.mdd_dict[key]
            curr_mdd_list.append(curr_mdd)

            # find solution in joint mdd
            sol_paths = []
            # succeeded, sol_paths = sol_in_joint_mdd()

        return succeeded, sol_paths

    def final_path(self, paths):
        self.sol.paths = paths
