import copy

# IncresingCostTreeSearch


class ICT:
    def __init__(self, path_costs):

        #
        self.cost_step = 1
        self.open = []
        self.closed = []
        self.init_path_costs = path_costs
        self.init_total_path_costs = sum(path_costs)

        # init
        self.open.append(ICTNode(path_costs))
        self.closed.append(ICTNode(path_costs))

    def get_ict_node(self):
        node = self.open.pop(0)
        self.expand_ict_node(node)
        return node

    def expand_ict_node(self, node):
        # successors = []
        for i, c in node:
            new_successor = node[:]
            new_successor[i] = c + self.cost_step
            # successors.append(new_successor)
            if new_successor not in self.closed:
                self.open.append(new_successor)


class ICTNode:
    def __init__(self, path_costs):
        self.path_costs = path_costs
        self.total_path_costs = sum(path_costs)
