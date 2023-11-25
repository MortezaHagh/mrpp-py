from collections import defaultdict
from common.collision_check import collision_check


class Sol(object):
    def __init__(self):
        self.nodes = 0


class EvaluateCollisions:
    def __init__(self, model, paths_i, first_collision=False):

        self.model = model

        # final paths
        paths = []
        self.is_col = False
        self.coll_list = []
        self.coll_steps = []
        self.merged_coll_list = []

        #
        for i, path_nodes in enumerate(paths_i):
            g_node = self.model.robots[i].goal_node

            g_ind = path_nodes.index(g_node)
            i = g_ind+1
            while i < len(path_nodes):
                if path_nodes[i] != g_node:
                    g_ind = i+1
                i += 1
            path_nodes_g = path_nodes[:g_ind+1]

            path = Sol()
            path.nodes = path_nodes_g

            paths.append(path)

        # final paths
        self.paths = paths

        # collision check
        self.is_col, self.coll_list, self.coll_steps = collision_check(paths, first_collision=first_collision, do_print=False)

        #
        self.merged_coll_list = self.merge_collisions_list(self.coll_list)

    # ----------------------------------------------------------------

    def build_graph(self, lists):
        graph = defaultdict(set)

        for i, li1 in enumerate(lists):
            for j, li2 in enumerate(lists):
                if i != j and any(elem in li1 for elem in li2):
                    graph[i].add(j)
                    graph[j].add(i)

        return graph

    def find_connected_components(self, graph):
        visited = set()
        components = []

        def dfs(node, component):
            visited.add(node)
            component.add(node)
            for neighbor in graph[node]:
                if neighbor not in visited:
                    dfs(neighbor, component)

        for node in graph:
            if node not in visited:
                component = set()
                dfs(node, component)
                components.append(component)

        return components

    def merge_collisions_list(self, lists_i):
        lists = [l for l in lists_i if len(l) > 0]

        if len(lists) < 1:
            return []

        if len(lists) < 2:
            result = [list(set(lists[0]))]
            return result

        graph = self.build_graph(lists)
        connected_components = self.find_connected_components(graph)

        all_connected_components = []
        for c in connected_components:
            all_connected_components.extend(list(c))

        non_connected_components = [i for i in range(len(lists)) if i not in all_connected_components]

        result = []
        for component in connected_components:
            merged_list = []
            for node in component:
                merged_list.extend(lists[node])
            result.append(list(set(merged_list)))

        for nc in non_connected_components:
            result.append(lists[nc])

        return result
