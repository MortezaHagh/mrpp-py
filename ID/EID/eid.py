import time
import copy
from common.astar import AStar
from common.support import SolM
from common.plottingM import Plotter
from ID.EID.astar_multi_eid import AstarMultiID
from common.evaluate_collision import EvaluateCollisions


class Steps:
    def __init__(self, r_groups, free_group_ids, counter, ID_groups):
        self.step = counter
        self.r_groups = [r_groups[i] for i in free_group_ids]
        self.n_closed = []
        self.n_final_open = []
        for jjj in free_group_ids:
            self.n_closed.append(ID_groups[jjj].n_closed)
            self.n_final_open.append(ID_groups[jjj].n_final_open)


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
        self.k2 = setting_mrpp["k2"]
        self.rc_coeff = setting_mrpp["rc_coeff"]
        self.op_method = setting_mrpp["op_method"]
        self.after_reached = setting_mrpp["after_reached"]

        # model
        self.model = model
        self.robot_v = [i for i in range(self.model.robot_count)]

        # initialize
        print("initializing MRPP ... ")
        self.initialize()

    # ID Groups ================================================

        counter = 0
        feasible = False
        ID_groups = []
        all_steps = []
        paths = [None for i in self.robots_v]
        r_groups = [[i] for i in self.robots_v]
        prev_r_groups = [[i] for i in self.robots_v]

        # ------------------------------------------------------
        while not feasible:

            # Groups
            ID_groups = []
            as_groups = [[self.as_list[i] for i in g] for g in r_groups]
            for i, cg in enumerate(r_groups):
                ID_groups.append(AstarMultiID(model, setting_mrpp, as_groups[i], cg, paths, self.plotter))

                # update paths
                for j in range(len(cg)):
                    paths[cg[j]] = ID_groups[-1].sol.paths[j]

                # update statistics
                self.update_statistics(ID_groups[-1])

            # Evaluate Collisions
            feasible = True
            free_group_ids = []
            collison_group_ids = []
            prev_r_groups = r_groups[:]
            r_groups = []

            #  evl collision
            eval = EvaluateCollisions(self.model, paths, first_collision=True)
            if eval.is_col:
                feasible = False
                temp_r_groups = eval.merged_coll_list

                # r_groups
                for trg in temp_r_groups:
                    rg_ind = -1
                    for irg, rg in enumerate(r_groups):
                        if not set(trg).isdisjoint(set(rg)):
                            r_groups[irg] = list(set(trg).union(set(rg)))
                            rg_ind = irg
                            break
                    if rg_ind == -1:
                        r_groups.append(trg)
                    for iprg, prg in enumerate(prev_r_groups):
                        if not set(trg).isdisjoint(set(prg)):
                            collison_group_ids.append(iprg)
                            r_groups[-1] = list(set(r_groups[rg_ind]).union(set(prg)))
                            # break # imp todo
                collison_group_ids = list(set(collison_group_ids))
                free_group_ids = list(set(list(range(len(prev_r_groups)))
                                          ).symmetric_difference(set(collison_group_ids)))

                # new_step
                new_step = Steps(prev_r_groups, free_group_ids, counter, ID_groups)
                all_steps.append(new_step)

            # update counter - display
            counter += 1
            self.display_info(eval.merged_coll_list, counter, r_groups, all_steps)

        # --------------------------------------------------

        # Sol and path
        self.sol = SolM()
        self.sol.paths = paths

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - self.start_time, 4)

        # postprocess steps
        new_step = Steps(prev_r_groups, list(range(len(prev_r_groups))), counter, ID_groups)
        all_steps.append(new_step)
        self.finalize_steps(all_steps)
        print()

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

    def update_statistics(self, ID_groups):
        self.n_opened += ID_groups.n_opened
        self.n_reopened += ID_groups.n_reopened
        self.n_expanded_1 += ID_groups.n_expanded_1
        self.n_expanded_2 += ID_groups.n_expanded_2
        self.n_unique += ID_groups.n_unique

    def finalize_steps(self, all_steps):
        for i1 in range(len(all_steps)-1, 0, -1):
            for g1 in all_steps[i1].r_groups:
                for i2 in range(i1-1, -1, -1):
                    for i3 in range(len(all_steps[i2].r_groups)-1, -1, -1):
                        if not set(g1).isdisjoint(set(all_steps[i2].r_groups[i3])):
                            del all_steps[i2].r_groups[i3]
                            del all_steps[i2].n_closed[i3]
                            del all_steps[i2].n_final_open[i3]

        for s1 in all_steps:
            for i1 in range(len(s1.n_closed)):
                self.n_closed += s1.n_closed[i1]
                self.n_final_open += s1.n_final_open[i1]

    def display_info(self, merged_coll_list, counter, r_groups, all_steps):
        print("EID, collisions:", merged_coll_list)
        print("EID, r_groups:", r_groups)
        print("EID, ==================================== ")
