import numpy as np
from collections import defaultdict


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
        self.is_col, self.coll_list, self.coll_steps = find_collisions(paths, first_collision=first_collision, do_print=False)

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


def find_collisions(paths, first_collision=False, do_print=False):

    robot_count = len(paths)
    pl = [len(p.nodes) for p in paths]
    pl = np.array(pl)
    inds = np.argsort(pl)
    inds = inds[-1::-1]

    coll_lists = [[] for i in range(robot_count)]
    coll_steps = [[] for i in range(robot_count)]
    collision_step = None

    # collision check
    flag = False
    if do_print:
        print("\n---- collision check ----")

    for i in range(robot_count-1):
        for j in range(i+1, robot_count):
            jl = pl[inds[j]]
            il = pl[inds[i]]
            collision_flag_1 = False
            for k in range(il):
                cs = k
                collision_flag_2 = False
                if k <= jl-1:
                    if paths[inds[i]].nodes[k] == paths[inds[j]].nodes[k]:
                        flag = True
                        collision_flag_2 = True
                        if do_print:
                            print("collision type 1, robot", inds[i], "and ", inds[j], "in", k)

                    if k < il - 1 and k < jl - 1 and (
                            paths[inds[i]].nodes[k] == paths[inds[j]].nodes[k + 1]) and (
                            paths[inds[i]].nodes[k + 1] == paths[inds[j]].nodes[k]):
                        flag = True
                        collision_flag_2 = True
                        cs = k + 1
                        if do_print:
                            print("collision type 2, robot", inds[i], "and ", inds[j], "in", k)

                if k >= jl:
                    if paths[inds[i]].nodes[k] == paths[inds[j]].nodes[jl-1]:
                        flag = True
                        collision_flag_2 = True
                        if do_print:
                            print("collision type 3, robot", inds[i], "and ", inds[j], "in", k)

                if collision_flag_2:
                    collision_step = cs
                    collision_flag_1 = True
                    if first_collision:
                        break

            if collision_flag_1:
                coll_lists[inds[i]].append(inds[j])
                coll_steps[inds[i]].append(collision_step)
                if first_collision:
                    break
        #
        if len(coll_lists[inds[i]]) > 0:
            coll_lists[inds[i]].append(inds[i])
            coll_lists[inds[i]] = list(set(coll_lists[inds[i]]))
            if first_collision:
                # return flag, coll_lists, coll_steps
                break

    if not flag:
        if do_print:
            print(" No Collision!")

    # cleanup
    coll_lists = [cl for cl in coll_lists if cl]
    coll_steps = [cs for cs in coll_steps if cs]

    return flag, coll_lists, coll_steps
