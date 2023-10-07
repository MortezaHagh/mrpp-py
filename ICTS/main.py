import time
import copy
from common.astar_2 import AStar
from ICTS.ict import ICT


class Main:
    def __init__(self, model, setting_mrpp):

        # statistics
        self.n_closed = 0
        self.n_opened = 0

        # model
        self.model = model
        self.robots_v = list(range(self.model.robot_count))

        # initialize
        print("initializing MRPP ... ")
        self.initialize()

        # solve_mrpp
        print("starting MRPP")
        print(" ---------------------- ")
        self.solve()

        # end process time
        self.end_time = time.process_time()
        self.sol.proc_time = round(self.end_time - self.start_time, 4)

    def initialize(self):

        # Initialize Astars
        self.as_list = []
        for i in range(self.model.robot_count):
            self.as_list.append(AStar(copy.copy(self.model), i))

        # all (n) optimal paths
        all_opt_paths = [None for i in self.robots_v]
        all_opt_costs = [None for i in self.robots_v]

        # run astars
        g_costs = []
        for i, ast in enumerate(self.as_list):
            ast.astar()
            g_costs.append(ast.get_g_cost(ast.model.robot.start_node))
            all_opt_paths[i], all_opt_costs[i] = (ast.get_all_opt_paths(ast.model.robot.start_node))

        # start process time
        self.end_time = 0
        self.start_time = time.process_time()

        # starts - goals
        self.goal_nodes = [r.goal_node for r in self.model.robots]
        self.start_nodes = [r.start_node for r in self.model.robots]

        # ICT
        self.ict = ICT(g_costs)

    def solve(self):
        while (len(self.ict.open) > 0):

            # current ict node
            current_ict_node = self.ict.get_ict_node()
            for r in self.robots_v:
                self.as_list[r].get_all_paths_with_cost(level_cost=current_ict_node[r])

            # create paths
            #

            # check for feasible path
