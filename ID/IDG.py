import time
import copy
from common.astar import AStar
from common.support import SolM
from common.plottingM import Plotter
from ID.astar_multi_ID import AstarMultiID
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
        all_iteration = []
        paths = [None for i in self.robots_v]
        r_groups = [[i] for i in self.robots_v]
        prev_r_groups = [[i] for i in self.robots_v]

        # ------------------------------------------------------
        while not feasible:

            # Groups
            ID_groups = []
            as_groups = [[self.as_list[i] for i in g] for g in r_groups]
            for i, cg in enumerate(r_groups):
                ID_groups.append(AstarMultiID(model, setting_mrpp, as_groups[i], cg, self.plotter))

                #
                for j in range(len(cg)):
                    paths[cg[j]] = ID_groups[-1].sol.paths[j]

                # update statistics
                self.n_closed += ID_groups[-1].n_closed
                self.n_final_open += ID_groups[-1].n_final_open
                self.n_opened += ID_groups[-1].n_opened
                self.n_reopened += ID_groups[-1].n_reopened
                self.n_expanded_1 += ID_groups[-1].n_expanded_1
                self.n_expanded_2 += ID_groups[-1].n_expanded_2
                self.n_unique += ID_groups[-1].n_unique

            # Evaluate Collisions
            feasible = True
            free_group_ids = []
            collison_group_ids = []
            all_collided_robots = []
            prev_r_groups = r_groups[:]
            r_groups = []

            #  evl collision
            eval = EvaluateCollisions(self.model, paths)
            if eval.is_col:
                feasible = False
                temp_r_groups = eval.merged_coll_list

                # r_groups - all_collided_robots
                for trg in temp_r_groups:
                    r_groups.append(trg)
                    all_collided_robots.extend(trg[:])
                    for rr in trg:
                        for iprg, prg in enumerate(prev_r_groups):
                            if rr in prg:
                                collison_group_ids.append(iprg)
                                r_groups[-1] = list(set(r_groups[-1]).union(set(prg)))
                                break
                collison_group_ids = list(set(collison_group_ids))
                free_group_ids = list(set(list(range(len(prev_r_groups)))
                                          ).symmetric_difference(set(collison_group_ids)))
                all_iteration.append(free_group_ids)

                # update statistics
                for jjj in collison_group_ids:
                    self.n_closed -= ID_groups[jjj].n_closed
                    self.n_final_open -= ID_groups[jjj].n_final_open

                print("SID, collisions:", eval.merged_coll_list)
                if r_groups == [] or r_groups == [[]]:
                    raise

        # ------------------------------------------------------

            #
            counter += 1
            print("SID, counter: " + str(counter))
            print("SID, r_groups:", r_groups)
            print("SID, collison_group_ids:", collison_group_ids)
            print("SID, all_iteration:", all_iteration)
            print("SID, ==================================== ")

        # --------------------------------------------------

        # Sol and path
        self.sol = SolM()
        self.sol.paths = paths

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - self.start_time, 4)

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
