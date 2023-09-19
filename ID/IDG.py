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
        paths = [None for i in self.robots_v]
        r_groups = [[i] for i in self.robots_v]
        while not feasible:

            #
            groups = []
            as_groups = [[self.as_list[i] for i in g] for g in r_groups]
            for i in range(len(r_groups)):
                groups.append(AstarMultiID(model, setting_mrpp, as_groups[i], r_groups[i], self.plotter))
                for j in range(len(r_groups[i])):
                    paths[r_groups[i][j]] = groups[-1].sol.paths[j]

            #
            feasible = True
            eval = EvaluateCollisions(self.model, paths)
            if (eval.is_col):
                feasible = False
                r_groups = eval.merged_coll_list

            #
            counter += 1
            print("SID, counter:  " + str(counter))
            print("SID, collisions:  ", eval.merged_coll_list)

        # --------------------------------------------------

        # Sol and path
        self.sol = SolM()
        for g in groups:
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
