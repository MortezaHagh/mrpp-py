import time
import copy
from ICTS_E_ID.ict import ICT
from ICTS_E_ID.mdd import MDD
from common.astar import AStar
from common.support import SolM
from ICTS_E_ID.mdd import find_paths_in_joint_mdd


class ICTS:
    def __init__(self, model, mddo_dict, setting_mrpp, as_list, r_list, all_paths, fixed_path_ids=[],
                 all_ict_costs=None, goal_max_ict_cost=False, start_time=None):

        # model
        self.r_list = r_list
        self.model = copy.deepcopy(model)
        self.model.robot_count = len(r_list)
        self.robots_v = [i for i in range(len(r_list))]
        self.model.robots = [self.model.robots[i] for i in r_list]

        # For ICTS - settings
        self.goal_max_ict_cost = goal_max_ict_cost
        self.all_ict_costs = all_ict_costs
        self.mddo_dict = mddo_dict
        self.start_time = start_time
        self.curr_max_ict_cost = None
        self.max_time = setting_mrpp["max_time"]

        # all_paths- fixed_paths
        self.all_paths = all_paths
        self.fixed_paths = [all_paths[i] for i in fixed_path_ids]
        self.other_robots_v = [i for i in range(len(all_paths)) if i not in r_list]
        self.other_paths = [self.all_paths[i] for i in self.other_robots_v]

        # A* list
        self.as_list = as_list

        # initialize
        self.initialize()

        # solve_mrpp
        # print("ICTS: starting MRPP", self.r_list)
        self.icts()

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

        # run astars
        g_costs = []
        for i in self.robots_v:
            g_costs.append(self.as_list[i].get_g_cost(self.model.robots[i].start_node))

        # upper bound
        self.upper_bound = (self.model.robot_count**2) * (self.model.nodes.count)

        # sol
        self.sol = SolM()
        self.curr_ict_cost = []

        # ICT
        # ict_cost = []
        # for i, r_ind in enumerate(self.r_list):
        #     if r_ind in self.all_ict_costs:
        #         ict_cost.append(self.all_ict_costs[r_ind])
        #     else:
        #         ict_cost.append(g_costs[i])
        # self.ict = ICT(ict_cost)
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

            #
            if self.goal_max_ict_cost:
                if self.goal_max_ict_cost < self.curr_max_ict_cost:
                    break
            else:
                for i, r_ind in enumerate(self.r_list):
                    self.all_ict_costs[r_ind] = curr_ict_cost[i]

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
            # print("mrpp: succeeded")
            self.sol.succeeded = True
            self.final_path(paths_c)
        else:
            # print("mrpp: failed")
            pass

    # ----------------------------------------------------------------

    def find_path_by_cost(self, curr_ict_cost):
        succeeded = False
        curr_mddo_list = []
        for i, c in enumerate(curr_ict_cost):
            ind_r = self.r_list[i]
            key = (ind_r, c)
            if key not in self.mddo_dict:
                prev_key = (ind_r, c-1)
                if prev_key in self.mddo_dict:
                    prev_mdd = self.mddo_dict[prev_key]
                    curr_mddo = MDD(model=self.model, id=i, depth=c, prev_mdd=prev_mdd, astaro=self.as_list[i])
                else:
                    curr_mddo = MDD(model=self.model, id=i, depth=c, prev_mdd=None, astaro=self.as_list[i])
                self.mddo_dict[key] = curr_mddo
            else:
                curr_mddo = self.mddo_dict[key]
            curr_mddo_list.append(curr_mddo)

        # find solution (paths) in joint mdd
        sol_paths = []
        succeeded, sol_paths = find_paths_in_joint_mdd(curr_mddo_list, self.fixed_paths, self.other_paths)

        return succeeded, sol_paths

    def check_upper_bound(self, curr_ict_cost):
        return sum(curr_ict_cost) < self.upper_bound

    def final_path(self, paths_c):
        paths = [[] for i in self.robots_v]
        for pc in paths_c:
            for i in self.robots_v:
                paths[i].append(pc[0][i])

        self.sol.paths = paths

    def final_statistics(self):
        self.n_opened = self.ict.count
        # self.n_expanded_1
        # self.n_expanded_2
