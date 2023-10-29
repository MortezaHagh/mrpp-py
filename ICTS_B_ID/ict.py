# IncresingCostTreeSearch

class ICT:
    def __init__(self, path_costs):

        #
        self.count = 0
        self.robot_count = len(path_costs)
        self.cost_step = 1
        self.open = []
        self.closed = []
        self.init_path_costs = path_costs
        self.init_total_path_costs = sum(path_costs)

        # init
        self.open.append(ICTNode(path_costs))
        self.closed.append(path_costs)

    def get_ict_node(self):
        node = self.open.pop(0)
        # self.expand_ict_node(node)
        self.expand_ict_node_2(node)
        return node

    def expand_ict_node(self, ict_node):
        for i in range(self.robot_count):
            new_path_costs = ict_node.path_costs[:]
            new_path_costs[i] += self.cost_step
            new_successor = ICTNode(new_path_costs)
            if new_path_costs not in self.closed:
                self.count += 1
                self.open.append(new_successor)
                self.closed.append(new_path_costs)

    # sort
    def expand_ict_node_1(self, ict_node):
        sorted_costs = sorted(ict_node.path_costs)
        for ci in sorted_costs:
            i = ict_node.path_costs.index(ci)
            new_path_costs = ict_node.path_costs[:]
            new_path_costs[i] += self.cost_step
            new_successor = ICTNode(new_path_costs)
            if new_path_costs not in self.closed:
                self.count += 1
                self.open.append(new_successor)
                self.closed.append(new_path_costs)

    # minimize max step
    def expand_ict_node_2(self, ict_node):
        min_cost = min(ict_node.path_costs)
        min_ind = ict_node.path_costs.index(min_cost)
        new_path_costs = ict_node.path_costs[:]
        new_path_costs[min_ind] += self.cost_step
        if new_path_costs not in self.closed:
            self.count += 1
            new_successor = ICTNode(new_path_costs)
            self.open.append(new_successor)
            self.closed.append(new_path_costs)
        else:
            raise
            # max_cost = max(ict_node.path_costs)
            # max_ind = ict_node.path_costs.index(max_cost)
            # new_path_costs = ict_node.path_costs[:]
            # new_path_costs[min_ind] += self.cost_step
            # new_successor = ICTNode(new_path_costs)
            # if new_path_costs not in self.closed:
            #     self.open.append(new_successor)
            #     self.closed.append(new_path_costs)
            # else:
            #     raise


class ICTNode:
    def __init__(self, path_costs):
        self.path_costs = path_costs
        self.total_path_costs = sum(path_costs)
