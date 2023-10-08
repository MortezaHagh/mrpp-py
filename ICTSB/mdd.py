import copy
from collections import defaultdict


class MDD:
    def __init__(self, model, id, depth, prev_mdd=None):
        self.id = id
        self.depth = depth
        self.bfso = {}
        self.mdd = None
        self.levels = defaultdict(set)
        self.start_node = model.robots[id].start_node
        self.goal_node = model.robots[id].goal_node

        #
        if prev_mdd:
            if (prev_mdd.depth < depth):  # todo
                if (prev_mdd.id == id):  # todo
                    self.generate_mdd(model, prev_mdd.bfso)
        else:
            self.generate_mdd(model)

    # -----------------------------------------------------

    def generate_mdd(self, model, prev_bfso=None):
        cur_bfso = self.generate_mdd_to_depth(model, prev_bfso)
        self.bfso = cur_bfso

        # mdd from bfs
        if (self.bfs2mdd()):
            self.generate_levels()

    def generate_mdd_to_depth(self, model, prev_bfso=None):
        if prev_bfso is None:
            prev_bfso = BFS(depth=0)
            prev_bfso.front_list.append((self.start_node, 0))
        cur_bfso = self.bfs_operation(model, prev_bfso)
        return cur_bfso

    def bfs_operation(self, model, bfso_i):
        bfso = BFS(self.depth, bfso_i)
        front_list = bfso.front_list[:]

        while front_list:
            current_front = front_list.pop(0)
            cur_node, cur_depth = current_front
            next_depth = cur_depth + 1

            successors = model.neighbors[cur_node]
            succ_fronts = [(s.node, next_depth) for s in successors]
            succ_fronts.append((cur_node, next_depth))
            for succ_front in succ_fronts:
                if next_depth <= self.depth:
                    bfso.pred_tree_dict[succ_front].add(current_front)
                    bfso.pred_tree_next_dict[succ_front].add(current_front)
                    if not succ_front in bfso.visited_set:
                        front_list.append(succ_front)
                        bfso.visited_set.add(succ_front)
                if next_depth == self.depth + 1:
                    bfso.front_set.add(succ_front)
                    bfso.front_pred_dict[succ_front].add(current_front)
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


class BFS:
    def __init__(self, depth, bfso=None):
        self.depth = depth
        self.visited_set = set()
        self.pred_tree_dict = defaultdict(set)
        self.pred_tree_next_dict = defaultdict(set)
        self.front_set = set()
        self.front_pred_dict = defaultdict(set)
        self.front_list = []

        #
        if bfso is not None:
            self.visited_set = bfso.visited_set
            self.pred_tree_dict = bfso.pred_tree_next_dict
            self.front_list = bfso.front_list
