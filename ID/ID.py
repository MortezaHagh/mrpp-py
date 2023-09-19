import time
import copy
from common.astar import AStar
from common.plottingM import Plotter


class Groups:
    def __init__(self, model, setting_mrpp):
        
        # statistics
        self.n_closed = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0
        self.n_final_open = 0
        self.n_unique = 0

        # # setting
        # self.do_plot = False  # True False
        # self.rc_coeff = setting_mrpp["rc_coeff"]
        # self.op_method = setting_mrpp["op_method"]
        # self.after_reached = setting_mrpp["after_reached"]
        # self.k2 = setting_mrpp["k2"]

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        # initialize
        print("initializing MRPP ... ")
        self.initialize()# Initialize Astars
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # run astars
        g_costs = []
        for ast in self.as_list:
            ast.astar()
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))

        
        # plot
        if self.do_plot:
            plot_dyno = False  # False True
            self.plotter = Plotter(self.model, plot_dyno)

        
        # run astars
        g_costs = []
        for ast in self.as_list:
            ast.astar()
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))

        
        # start process time
        self.end_time = 0
        self.start_time = time.process_time()





        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - self.start_time, 4)


        