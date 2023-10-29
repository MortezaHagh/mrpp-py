import time
import copy
from common.astar import AStar
from common.support import SolM
from common.plottingM import Plotter
from ID.EID.asm_eid import AstarMultiID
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
        self.max_indep = 0

        # setting
        self.do_plot = False  # True False
        self.setting_mrpp = setting_mrpp
        self.max_time = setting_mrpp["max_time"]

        # model
        self.model = model
        self.robot_v = [i for i in range(self.model.robot_count)]

        # initialize
        # print("initializing MRPP ... ")
        self.initialize()

        # MAIN MRPP ID
        self.mrpp_id()

    # ID Groups ================================================

    def mrpp_id(self):

        # init
        counter = 0
        feasible = False
        ID_groups = []
        fixed_path_ids = []
        paths = [None for i in self.robots_v]
        r_groups = [[i] for i in self.robots_v]
        r_all_groups = r_groups[:]
        conflict_record_list = []

        # ------------------------------------------------------
        conditions = True
        while (not feasible) and conditions:

            #
            if (time.process_time()-self.start_time) > self.max_time:
                feasible = False
                break

            #
            if r_groups:
                group_sizes = [len(g) for g in r_groups]
                self.max_indep = max(max(group_sizes), self.max_indep)

            # MRPP for Groups
            as_groups = [[self.as_list[i] for i in g] for g in r_groups]
            for i, cg in enumerate(r_groups):
                ID_groups.append(
                    AstarMultiID(
                        model=self.model, setting_mrpp=self.setting_mrpp, as_list=as_groups[i],
                        r_list=cg, all_paths=paths, fixed_path_ids=fixed_path_ids, start_time=self.start_time,
                        plotter=self.plotter))

                # update paths
                try:
                    for j in range(len(cg)):
                        paths[cg[j]] = ID_groups[-1].sol.paths[j]
                except:
                    conditions = False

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
                fix_success = False

                # update_groups
                collison_group_ids, r_groups = self.update_groups(eval, r_all_groups)

                # try to solve conflicts
                if set(r_groups[0]) not in conflict_record_list:
                    # update conflcit
                    conflict_record_list.append(set(r_groups[0]))
                    fix_success, f_paths = self.solve_conflicts(ID_groups, paths, r_all_groups, collison_group_ids, eval)
                else:
                    conflict_record_list.remove(set(r_groups[0]))

                # update r_all_groups & ID_groups
                if fix_success:
                    r_groups = []
                    paths = f_paths[:]
                    # continue
                else:
                    collison_group_ids.sort()
                    collison_group_ids.reverse()
                    for rid in collison_group_ids:
                        r_all_groups.pop(rid)
                        ID_groups.pop(rid)
                    r_all_groups.extend(r_groups)

            # update counter - display
            counter += 1
            # self.display_info(eval.merged_coll_list, counter, r_groups)

        # --------------------------------------------------

        # Sol and path
        self.sol = SolM()
        self.sol.paths = paths
        self.sol.succeeded = feasible
        self.sol.max_indep = self.max_indep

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
        collison_group_ids = list(set(collison_group_ids))
        return collison_group_ids, r_groups

    def update_statistics(self, ID_groups):
        self.n_opened += ID_groups.n_opened
        self.n_reopened += ID_groups.n_reopened
        self.n_expanded_1 += ID_groups.n_expanded_1
        self.n_expanded_2 += ID_groups.n_expanded_2
        self.n_unique += ID_groups.n_unique

    def solve_conflicts(self, ID_groups, paths, r_all_groups, collison_group_ids, eval):
        fix_success = True
        f_paths = paths[:]
        coll_r_g_1 = r_all_groups[collison_group_ids[0]]
        coll_r_g_2 = r_all_groups[collison_group_ids[1]]

        # g2 is fixed
        fixed_path_ids = coll_r_g_2[:]
        f_as_groups = [self.as_list[i] for i in coll_r_g_1]
        fix_id_g = AstarMultiID(model=self.model, setting_mrpp=self.setting_mrpp, as_list=f_as_groups, r_list=coll_r_g_1,
                                all_paths=paths, fixed_path_ids=fixed_path_ids, start_time=self.start_time, plotter=self.plotter)

        # update paths
        for jj in range(len(coll_r_g_1)):
            f_paths[coll_r_g_1[jj]] = fix_id_g.sol.paths[jj][:]

        # eval
        f_eval = EvaluateCollisions(self.model, f_paths, first_collision=False)

        # check cost
        flag_cost = False
        if ID_groups[collison_group_ids[0]].top_nodej.f_cost < fix_id_g.top_nodej.f_cost:
            flag_cost = True

        # check feasibility
        f_eval_coll_sets_list = [set(f) for f in f_eval.merged_coll_list]
        if (set(eval.merged_coll_list[0]) in f_eval_coll_sets_list) or (flag_cost):
            # g1 is fixed
            f_paths = paths[:]
            fix_success = False
            fixed_path_ids = coll_r_g_1[:]
            f_as_groups = [self.as_list[i] for i in coll_r_g_2]
            fix_id_g = AstarMultiID(model=self.model, setting_mrpp=self.setting_mrpp, as_list=f_as_groups, r_list=coll_r_g_2,
                                    all_paths=paths, fixed_path_ids=fixed_path_ids, start_time=self.start_time, plotter=self.plotter)

            # update paths
            for jj in range(len(coll_r_g_2)):
                f_paths[coll_r_g_2[jj]] = fix_id_g.sol.paths[jj][:]

            # eval
            f_eval = EvaluateCollisions(self.model, f_paths, first_collision=False)

            # check cost
            flag_cost = False
            if ID_groups[collison_group_ids[1]].top_nodej.f_cost == fix_id_g.top_nodej.f_cost:
                flag_cost = True

            # check feasibility
            if (set(eval.merged_coll_list[0]) not in f_eval_coll_sets_list) and (not flag_cost):
                fix_success = True

        #
        # if fix_success:
        #     print("EID, solve conflict: suceeded!")
        # else:
        #     print("EID, solve conflict: failed!")

        return fix_success, f_paths

    def display_info(self, merged_coll_list, counter, r_groups):
        print("EID, collisions:", merged_coll_list)
        print("EID, r_groups:", r_groups)
        print("EID, ==================================== ")
