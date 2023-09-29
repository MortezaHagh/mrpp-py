import time
import copy
from common.astar import AStar
from common.support import SolM
from common.plottingM import Plotter
from ID.EID.astar_multi_eid import AstarMultiID
from common.evaluate_collision import EvaluateCollisions


class IDGroups:
    def __init__(self, model, setting_mrpp):

        # statistics
        self.n_closed = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0
        self.n_final_open = 0
        self.n_unique = 0

        # setting
        self.do_plot = False  # True False
        self.setting_mrpp = setting_mrpp

        # model
        self.model = model
        self.robot_v = [i for i in range(self.model.robot_count)]

        # initialize
        print("initializing MRPP ... ")
        self.initialize()

        # MAIN MRPP ID
        self.mrpp_id()

    # ID Groups ================================================

    def mrpp_id(self):

        # init
        counter = 0
        feasible = False
        ID_groups = []
        prev_collison_group_ids = []
        fixed_path_ids = []
        paths = [None for i in self.robots_v]
        r_groups = [[i] for i in self.robots_v]
        r_all_groups = r_groups[:]

        # ------------------------------------------------------
        while not feasible:

            # MRPP for Groups
            as_groups = [[self.as_list[i] for i in g] for g in r_groups]
            for i, cg in enumerate(r_groups):
                ID_groups.append(AstarMultiID(model=self.model, setting_mrpp=self.setting_mrpp, as_list=as_groups[i],
                                              r_list=cg, all_paths=paths, fixed_path_ids=fixed_path_ids, plotter=self.plotter))

                # update paths
                for j in range(len(cg)):
                    paths[cg[j]] = ID_groups[-1].sol.paths[j]

                # update statistics
                self.update_statistics(ID_groups[-1])

            # Evaluate Collisions
            feasible = True
            r_groups = []
            fixed_path_ids = []

            # eval collision
            eval = EvaluateCollisions(self.model, paths, first_collision=True)

            # update groups --------------------------------
            if eval.is_col:
                feasible = False

                #
                collison_group_ids, r_groups = self.update_groups(eval, r_all_groups)

                if collison_group_ids in prev_collison_group_ids:
                    # update r_all_groups & ID_groups
                    collison_group_ids.sort()
                    collison_group_ids.reverse()
                    for rid in collison_group_ids:
                        r_all_groups.pop(rid)
                        ID_groups.pop(rid)
                    r_all_groups.extend(r_groups)
                    prev_collison_group_ids = []
                else:
                    # try to solve conflicts
                    print("try to solve conflicts -----")
                    coll_r_g_1 = r_all_groups[collison_group_ids[0]]
                    coll_r_g_2 = r_all_groups[collison_group_ids[1]]
                    fixed_path_ids = coll_r_g_2[:]
                    r_groups = [coll_r_g_1]

                #
                prev_collison_group_ids.append(collison_group_ids)

                # coll_g_ind_1 = r_all_groups[collison_group_ids[0]]
                # coll_g_ind_2 = r_all_groups[collison_group_ids[1]]
                # if ID_groups[coll_g_ind_1].fix(r_coll_groups, 0):
                #     pass
                # elif ID_groups[coll_g_ind_2].fix(r_coll_groups, 1):
                #     pass
                # else:
                #     pass

            # update counter - display
            counter += 1
            self.display_info(eval.merged_coll_list, counter, r_groups)

        # --------------------------------------------------

        # Sol and path
        self.sol = SolM()
        self.sol.paths = paths

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - self.start_time, 4)

        # postprocess
        for g in ID_groups:
            self.n_closed += g.n_closed
            self.n_final_open += g.n_final_open

    # ========================================================

    def initialize(self):

        #
        self.robots_v = list(range(self.model.robot_count))

        # plot
        self.plotter = None
        if self.do_plot:
            plot_dyno = False  # False True
            self.plotter = Plotter(self.model, plot_dyno)

        # A*s
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # run astars
        for ast in self.as_list:
            ast.astar()

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

    def update_groups(self, eval, r_all_groups):
        r_groups = []
        collison_group_ids = []
        r_coll_groups = eval.merged_coll_list

        # create new r_groups - update r_all_groups
        for r_coll_g in r_coll_groups:
            rg_ind = -1

            # check if there is intersection between r_coll_g and r_groups
            for i_rng, r_new_g in enumerate(r_groups):
                if not set(r_coll_g).isdisjoint(set(r_new_g)):
                    r_groups[i_rng] = list(set(r_coll_g).union(set(r_new_g)))
                    rg_ind = i_rng
                    break
            if rg_ind == -1:
                r_groups.append(r_coll_g)

            # check intersection between r_coll_g and last r_all_groups
            for i_rpg, r_all_g in enumerate(r_all_groups):
                if not set(r_coll_g).isdisjoint(set(r_all_g)):
                    collison_group_ids.append(i_rpg)
                    r_groups[-1] = list(set(r_groups[rg_ind]).union(set(r_all_g)))
                    # break # imp todo
        collison_group_ids = list(set(collison_group_ids))
        return collison_group_ids, r_groups

    def update_statistics(self, ID_groups):
        self.n_opened += ID_groups.n_opened
        self.n_reopened += ID_groups.n_reopened
        self.n_expanded_1 += ID_groups.n_expanded_1
        self.n_expanded_2 += ID_groups.n_expanded_2
        self.n_unique += ID_groups.n_unique

    def display_info(self, merged_coll_list, counter, r_groups):
        print("EID, collisions:", merged_coll_list)
        print("EID, r_groups:", r_groups)
        print("EID, ==================================== ")
