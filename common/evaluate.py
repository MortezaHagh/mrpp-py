import os
import csv
import numpy as np
from common.angle_diff import angle_diff
from common.collision_check import collision_check


class Sol(object):
    def __init__(self):
        self.x = 0
        self.y = 0
        self.dirs = 0
        self.nodes = 0
        self.turns = 0
        self.steps = 0
        self.length = 0
        self.smoothness = 0
        self.proc_time = 0


class Evaluate:
    def __init__(self, mrpp_obj, setting_result, setting_method):

        self.model = mrpp_obj.model

        # final paths
        paths = []
        self.is_col = False
        self.coll_list = []
        self.max_steps = 0
        self.total_steps = 0
        self.total_turns = 0
        self.total_length = 0
        self.total_smoothness = 0
        self.succeeded = mrpp_obj.sol.succeeded
        self.proc_time = mrpp_obj.sol.proc_time

        # # individual paths
        # indiv_paths = [ast.path_nodes for ast in mrpp_obj.as_list]
        # mrpp_obj.sol.paths - indiv_paths

        for i, path_nodes in enumerate(mrpp_obj.sol.paths):
            g_node = self.model.robots[i].goal_node

            g_ind = path_nodes.index(g_node)
            i = g_ind+1
            while i < len(path_nodes):
                if path_nodes[i] != g_node:
                    g_ind = i+1
                i += 1
            path_nodes_g = path_nodes[:g_ind+1]

            # g_ind = path_nodes[::-1].index(g_node)
            # g_ind = len(path_nodes)-g_ind
            # path_nodes_g  = path_nodes[:g_ind]

            path = Sol()
            path.nodes = path_nodes_g
            path.steps = len(path_nodes_g)
            path.x = [self.model.nodes.x[i] for i in path_nodes_g]
            path.y = [self.model.nodes.y[i] for i in path_nodes_g]
            path.dirs = self.node_to_dir(path_nodes_g)
            path.length = self.cal_cost(path.x, path.y)
            path.smoothness = self.cal_smoothness(path.nodes, path.dirs)
            path.turns = path.smoothness/(np.pi/2)

            paths.append(path)
            self.total_steps += path.steps
            self.total_turns += path.turns
            self.total_length += path.length
            self.total_smoothness += path.smoothness
            self.max_steps = max(path.steps, self.max_steps)

        # final paths
        self.paths = paths
        self.total_turns = round(self.total_turns, 2)
        self.total_length = round(self.total_length, 2)
        self.total_smoothness = round(self.total_smoothness, 2)

        # collision check
        self.is_col, self.coll_list, coll_steps = collision_check(paths, first_collision=False, do_print=False)
        if self.is_col:
            self.max_steps = 666666

        # statistics
        self.n_closed = mrpp_obj.n_closed
        self.n_opened = mrpp_obj.n_opened
        self.n_reopened = mrpp_obj.n_reopened
        self.n_expanded_1 = mrpp_obj.n_expanded_1
        self.n_expanded_2 = mrpp_obj.n_expanded_2

        if hasattr(mrpp_obj, 'n_expanded_3'):
            self.n_expanded_3 = mrpp_obj.n_expanded_3
        else:
            self.n_expanded_3 = 0

        if hasattr(mrpp_obj, 'max_indep'):
            self.max_indep = mrpp_obj.max_indep
        else:
            self.max_indep = 0

        self.n_final_open = mrpp_obj.n_final_open
        self.n_unique = mrpp_obj.n_unique

        #
        self.record(setting_result, setting_method)

    # -------------------------------------------------------------------

    def node_to_dir(self, nodes):
        dirs = []
        for i in range(1, len(nodes)):
            x1 = self.model.nodes.x[nodes[i-1]]
            y1 = self.model.nodes.y[nodes[i-1]]
            x2 = self.model.nodes.x[nodes[i]]
            y2 = self.model.nodes.y[nodes[i]]
            dy = y2-y1
            dx = x2-x1
            theta = np.arctan2(dy, dx)
            theta = round(theta, 3)
            dirs.append(theta)
        if len(dirs) > 0:
            dirs.append(dirs[-1])
        else:
            print("Evaluation: dirs is empty!")
        return dirs

    def cal_cost(self, x, y):
        dxPath = np.diff(x)
        dyPath = np.diff(y)
        dxPath2 = np.power(dxPath, 2)
        dyPath2 = np.power(dyPath, 2)
        path_length = sum(np.sqrt(np.add(dxPath2, dyPath2)))
        return path_length

    def cal_smoothness(self, nodes, dirs):
        dn = np.diff(nodes)
        dirs = np.array(dirs)
        dirs2 = dirs[np.where(dn != 0)]
        d_theta = [angle_diff(dirs2[i], dirs2[i-1])
                   for i in range(1, len(dirs2))]
        smoothness = sum(np.abs(d_theta))
        return smoothness

    def record(self, setting_result, setting_method):
        
        csv_path = os.path.join(setting_result["save_path"], setting_result["save_name"])
        with open(csv_path, 'a', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(
                [setting_result["id"], setting_result["mrpp"],
                 self.succeeded, self.model.robot_count ,self.max_indep,
                 self.max_steps, self.total_steps, self.proc_time, self.n_expanded_1, self.n_expanded_2, self.n_expanded_3,
                 self.n_unique, self.n_opened, self.n_reopened, self.n_final_open, self.n_closed])


def init_record(setting_result, setting_method):
    csv_path = os.path.join(setting_result["save_path"], setting_result["save_name"])
    with open(csv_path, 'a', newline='') as file:
        writer = csv.writer(file)
        writer.writerow([setting_result["id"], setting_result["mrpp"]])

# "id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time", "n_expanded_1",
#                      "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened", "n_final_open", "n_closed"
