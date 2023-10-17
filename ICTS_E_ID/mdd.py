import copy
import itertools
import numpy as np
from collections import defaultdict


class BFS:
    def __init__(self, depth, bfso=None):
        self.depth = depth
        self.visited_set = set()
        self.pred_tree_dict = defaultdict(set)
        self.pred_tree_next_dict = defaultdict(set)
        self.front_set = set()
        # self.front_pred_dict = defaultdict(set)
        self.front_list = []

        #
        if bfso is not None:
            self.visited_set = bfso.visited_set
            self.front_list = bfso.front_list
            self.pred_tree_dict = bfso.pred_tree_next_dict
            self.pred_tree_next_dict = bfso.pred_tree_next_dict

# ----------------------------------------------------------------


class MDD:
    def __init__(self, model, id, depth, prev_mdd=None, astaro=None):
        self.id = id
        self.depth = depth
        self.bfso = {}
        self.mdd = None
        self.levels = defaultdict(set)
        self.start_node = model.robots[id].start_node
        self.goal_node = model.robots[id].goal_node

        #
        if prev_mdd:
            if (prev_mdd.depth < depth):
                # if (prev_mdd.id == id):
                self.generate_mdd(model=model, prev_bfso=prev_mdd.bfso, astaro=astaro)
        else:
            self.generate_mdd(model=model, astaro=astaro)

    # -----------------------------------------------------

    def generate_mdd(self, model, prev_bfso=None, astaro=None):
        cur_bfso = self.generate_mdd_to_depth(model=model, prev_bfso=prev_bfso, astaro=astaro)
        self.bfso = cur_bfso

        # mdd from bfs
        self.bfs2mdd()
        # if (self.bfs2mdd()):
        #     self.generate_levels()

    def generate_mdd_to_depth(self, model, prev_bfso=None, astaro=None):
        if prev_bfso is None:
            prev_bfso = BFS(depth=0)
            prev_bfso.front_list.append((self.start_node, 0))
        cur_bfso = self.bfs_operation(model, prev_bfso, astaro)
        return cur_bfso

    def bfs_operation(self, model, bfso_i, astaro=None):
        bfso = BFS(self.depth, copy.deepcopy(bfso_i))
        front_list = bfso.front_list[:]

        while front_list:
            current_front = front_list.pop(0)
            cur_node, cur_depth = current_front
            next_depth = cur_depth + 1

            successors = model.neighbors[cur_node]
            succ_fronts = [(s.node, next_depth) for s in successors]
            succ_fronts.append((cur_node, next_depth))
            for succ_front in succ_fronts:
                if (next_depth <= self.depth) and (astaro.get_g_cost(succ_front[0]) <= (self.depth+0-succ_front[1])):
                    bfso.pred_tree_dict[succ_front].add(current_front)
                    bfso.pred_tree_next_dict[succ_front].add(current_front)
                    if not succ_front in bfso.visited_set:
                        front_list.append(succ_front)
                        bfso.visited_set.add(succ_front)
                # if next_depth == self.depth + 1:
                else:
                    bfso.front_set.add(succ_front)
                    # bfso.front_pred_dict[succ_front].add(current_front)
                    bfso.pred_tree_next_dict[succ_front].add(current_front)

        new_front_list = list(bfso.front_set)
        new_front_list.sort(key=lambda x: x[0])
        bfso.front_list = new_front_list
        return bfso

    # -----------------------------------------------------

    def bfs2mdd(self):
        goal_key = (self.goal_node, self.depth)
        bfso_curr_succ_list = []
        visited_set = set()
        mdd = defaultdict(set)

        if not self.bfso.pred_tree_dict[goal_key]:
            self.mdd = None
            return False

        for pred in self.bfso.pred_tree_dict[goal_key]:
            bfso_curr_succ_list.append((pred, goal_key))
            visited_set.add((pred, goal_key))

        while bfso_curr_succ_list:
            curr, succ = bfso_curr_succ_list.pop(0)
            mdd[curr].add(succ)
            for pred in self.bfso.pred_tree_dict[curr]:
                if (pred, curr) not in visited_set:
                    visited_set.add((pred, curr))
                    bfso_curr_succ_list.append((pred, curr))

        self.mdd = mdd
        return True

    def generate_levels(self):
        self.levels[0] = {self.start_node}
        for succs in self.mdd.values():
            for succ in succs:
                self.levels[succ[1]].add(succ[0])


# -----------------------------------------------------

def find_paths_in_joint_mdd(mddo_list, fixed_paths, other_paths):
    # check feasibility
    for mddo in mddo_list:
        if not mddo.mdd:
            return False, []

    # init
    depths = []
    start_nodes = []
    visited_set = set()
    for mddo in mddo_list:
        depths.append(mddo.depth)
        start_nodes.append(mddo.start_node)
    start_nodecj = (tuple(start_nodes), 0)

    #
    success = False
    robots_count = len(mddo_list)
    paths, visited_set = cal_paths_in_joint_mdd(
        mddo_list, None, start_nodecj, max(depths),
        visited_set, robots_count, fixed_paths, other_paths)
    if paths != []:
        success = True
    return success, paths


def cal_paths_in_joint_mdd(mddo_list, pred_nodej, curr_nodecj, max_depth, visited_set, robots_count, fixed_paths, other_paths):
    curr_nodej = curr_nodecj[0]
    curr_depth = curr_nodecj[1]

    # check collision
    if pred_nodej and do_collide(pred_nodej, curr_nodej, robots_count):
        return [], visited_set

    #
    if (curr_nodecj in visited_set) or (curr_depth > max_depth):
        return [], visited_set
    visited_set.add(curr_nodecj)

    # check goal
    if is_goal(curr_nodej, curr_depth, mddo_list):
        return [curr_nodecj], visited_set

    # dfs
    partial_paths = [curr_nodecj]
    joint_sussessors = get_joint_successors(mddo_list, curr_nodej, curr_depth, fixed_paths, other_paths)
    for nodej in joint_sussessors:
        succ_nodecj = (nodej, curr_depth+1)
        if succ_nodecj not in visited_set:
            p_paths, visited_set = cal_paths_in_joint_mdd(mddo_list, curr_nodej, succ_nodecj,
                                                          max_depth, visited_set, robots_count, fixed_paths, other_paths)
            if p_paths != []:
                partial_paths.extend(p_paths)
                return partial_paths, visited_set
    return [], visited_set

# ---------------------------------------------------


def do_collide(pred_nodej, curr_nodej, robots_count):
    if len(set(curr_nodej)) < robots_count:
        return True

    p12 = [(p, c) for p, c in zip(pred_nodej, curr_nodej) if p != c]
    p21 = [(c, p) for c, p in zip(curr_nodej, pred_nodej) if p != c]
    n_colls = set(p12).intersection(set(p21))
    if len(n_colls) > 0:
        return True

    return False


def is_goal(curr_nodej, curr_depth, mddo_list):
    for i, node in enumerate(curr_nodej):
        curr_mddo = mddo_list[i]
        if (curr_depth < curr_mddo.depth) or (curr_mddo.goal_node != node):
            return False
    return True


def get_joint_successors(mddo_list, curr_nodej, curr_depth, fixed_paths, other_paths):
    successors_list = []
    for i, node in enumerate(curr_nodej):
        curr_mddo = mddo_list[i]

        if (curr_mddo.goal_node == node) and (curr_depth >= curr_mddo.depth):
            curr_preds_nodes = [curr_mddo.goal_node]
        else:
            curr_preds = curr_mddo.mdd[(node, curr_depth)]
            curr_preds_nodes = [n[0] for n in curr_preds]

        # check collision with fixed paths
        final_pred_nodes = check_coll_with_fixes_paths(node, curr_depth, curr_preds_nodes, fixed_paths)
        successors_list.append(final_pred_nodes)

    joint_successors = list(itertools.product(*successors_list))

    if joint_successors:
        sorted_joint_successors = sort_successors(curr_nodej, joint_successors, curr_depth, other_paths)
    else:
        sorted_joint_successors = []

    return sorted_joint_successors


def sort_successors(curr_nodej, joint_successors, curr_depth, other_paths):

    n_pred_colls = []
    feas_succs = []
    for succ in joint_successors:
        n_coll = cal_pred_collisions(curr_nodej, succ, curr_depth, other_paths)
        n_pred_colls.append(n_coll)
        if n_coll == 0:
            feas_succs.append(succ)

    # # todo
    sort_inds = np.argsort(n_pred_colls)
    sorted_successors = [joint_successors[i] for i in sort_inds]
    return feas_succs  # sorted_successors feas_succs


def check_coll_with_fixes_paths(curr_node, curr_depth, curr_preds_nodes, fixed_paths):
    step = curr_depth + 1
    nodes = curr_preds_nodes
    p_nodes = [curr_node for i in curr_preds_nodes]

    final_pred_nodes = []
    for node, p_node in zip(nodes, p_nodes):
        flag = True
        for fp in fixed_paths:
            max_step = len(fp)-1
            if step > max_step:
                curr_step = max_step
                prev_step = max_step
            else:
                curr_step = step
                prev_step = step-1

            if node == fp[curr_step]:    # collision type 2
                flag = False
                break
            elif node == fp[prev_step]:    # collision type 1
                if p_node == fp[curr_step]:
                    flag = False
                    break
        if flag:
            final_pred_nodes.append(node)

    return final_pred_nodes


def cal_pred_collisions(curr_nodej, succ, curr_depth, other_paths):

    n_collisions = 0
    step = curr_depth + 1
    nodes = succ
    p_nodes = curr_nodej

    for node, p_node in zip(nodes, p_nodes):
        for opath in other_paths:
            if opath is None:
                continue
            max_step = len(opath)-1
            if step > max_step:
                curr_step = max_step
                prev_step = max_step
            else:
                curr_step = step
                prev_step = step-1

            if node == opath[curr_step]:    # collision type 2
                n_collisions += 1
            elif node == opath[prev_step]:    # collision type 1
                if p_node == opath[curr_step]:
                    n_collisions += 1
    return n_collisions
