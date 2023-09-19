import time
import copy
from common.astar import AStar
from common.support import SolM
from common.plottingM import Plotter


class Mstar:
    def __init__(self, model):

        # statistics
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded = 0
        self.n_final_open = 0
        self.n_unique = 0
        
        # setting
        self.do_plot = False  # True False
        self.rc_coeff = setting_mrpp["rc_coeff"]

        # model
        self.model = model

        # initialize
        print("initializing astars")
        self.initialize()

        # start process time
        self.end_time = 0
        start_time = time.process_time()

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - start_time, 4)

    # ---------------------------------------------------------------

    def initialize(self):

        # plot
        if self.do_plot:
            plot_dyno = False  # False True
            self.plotter = Plotter(self.model, plot_dyno)

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

        # Initialize Astars
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # run astars
        paths = []
        for ast in self.as_list:
            ast.astar()
            paths.append(ast.path_nodes)

        # final sol and path
        self.sol = SolM()
        self.sol.paths = paths

    # ---------------------------------------------------------------
