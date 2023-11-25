import time
import copy
from ICTS_B.ict import ICT
from ICTS_B.mdd import MDD
from common.astar import AStar
from common.support import SolM
from ICTS_B.mdd import find_paths_in_joint_mdd


class ICTS:
    def __init__(self, model, setting_mrpp):

        # settings
        self.max_time = setting_mrpp["max_time"]

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        #
        self.mddo_dict = {}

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

        # run astars
        g_costs = []
        for i, ast in enumerate(self.as_list):
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))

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
            curr_ict_node = self.ict.get_ict_node()
            curr_ict_cost = curr_ict_node.path_costs[:]
            self.curr_max_ict_cost = max(curr_ict_cost)

            # check upper bound
            is_ub_valid = self.check_upper_bound(curr_ict_cost)
            if not is_ub_valid:
                break

            # ######## find path with cost ------------------------
            succeeded, paths_c = self.find_path_by_cost(curr_ict_cost)

            #
            if succeeded:
                break
            else:
                self.n_expanded_1 += 1

        #
        if succeeded:
            print("mrpp: succeeded")
            self.sol.succeeded = True
            self.final_path(paths_c)
        else:
            print("mrpp: failed")

    # ----------------------------------------------------------------

    def find_path_by_cost(self, curr_ict_cost):
        succeeded = False
        curr_mddo_list = []
        for i, c in enumerate(curr_ict_cost):
            key = (i, c)
            if key not in self.mddo_dict:
                prev_key = (i, c-1)
                if prev_key in self.mddo_dict:
                    prev_mdd = self.mddo_dict[prev_key]
                    curr_mddo = MDD(model=self.model, id=i, depth=c, prev_mdd=prev_mdd)
                else:
                    curr_mddo = MDD(model=self.model, id=i, depth=c, prev_mdd=None)
                self.mddo_dict[key] = curr_mddo
            else:
                curr_mddo = self.mddo_dict[key]
            curr_mddo_list.append(curr_mddo)

        # find solution (paths) in joint mdd
        sol_paths = []
        succeeded, sol_paths = find_paths_in_joint_mdd(curr_mddo_list)

        return succeeded, sol_paths

    def check_upper_bound(self, curr_ict_cost):
        return sum(curr_ict_cost) < self.upper_bound

    def final_path(self, paths_c):
        paths = [[] for i in self.robots_v]
        for pc in paths_c:
            for i in self.robots_v:
                paths[i].append(pc[0][i])

        self.sol.paths = paths
