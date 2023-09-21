import numpy as np


def collision_check(paths, first_collision=False, do_print=False):

    robot_count = len(paths)
    pl = [len(p.nodes) for p in paths]
    pl = np.array(pl)
    inds = np.argsort(pl)
    inds = inds[-1::-1]

    coll_lists = [[] for i in range(robot_count)]

    # collision check
    flag = 0
    if do_print:
        print("\n---- collision check ----")

    for i in range(robot_count-1):
        for j in range(i+1, robot_count):
            jl = pl[inds[j]]
            il = pl[inds[i]]
            for k in range(il):
                collision_flag = False
                if k <= jl-1:
                    if paths[inds[i]].nodes[k] == paths[inds[j]].nodes[k]:
                        flag = 1
                        collision_flag = True
                        if do_print:
                            print("collision type 1, robot", inds[i], "and ", inds[j], "in", k)

                    if k < il-1 and k < jl-1 and (paths[inds[i]].nodes[k] == paths[inds[j]].nodes[k+1]) and (paths[inds[i]].nodes[k+1] == paths[inds[j]].nodes[k]):
                        flag = 1
                        collision_flag = True
                        if do_print:
                            print("collision type 2, robot", inds[i], "and ", inds[j], "in", k)

                if k >= jl:
                    if paths[inds[i]].nodes[k] == paths[inds[j]].nodes[jl-1]:
                        flag = 1
                        collision_flag = True
                        if do_print:
                            print("collision type 3, robot", inds[i], "and ", inds[j], "in", k)

                if collision_flag:
                    coll_lists[inds[i]].append(inds[j])
                    if first_collision:
                        break
        #
        if len(coll_lists[inds[i]]) > 0:
            coll_lists[inds[i]].append(inds[i])
            coll_lists[inds[i]] = list(set(coll_lists[inds[i]]))
            if first_collision:
                break

    if not flag:
        if do_print:
            print(" No Collision!")

    return flag, coll_lists
