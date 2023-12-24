import os
import json
import numpy as np


class ModelInputs():
    def __init__(self, map_id=2, nr=10, ind=0, model_path=None):
        # print("Inputs for creating model")

        #
        self.nr = nr
        self.ind = ind
        self.model_path = model_path

        #
        self.method = "coords"  # coords
        self.lim = None
        self.x_min = None
        self.y_min = None
        self.x_max = None
        self.y_max = None
        self.obst_count = None
        self.x_obst = None
        self.y_obst = None
        self.obst_nodes = []
        self.robot_count = None
        self.heading = None
        self.xs = None
        self.ys = None
        self.xt = None
        self.yt = None
        self.s_nodes = None
        self.g_nodes = None

        # maps
        if map_id == 1:
            self.map_1()
        elif map_id == 2:
            self.map_2()
        elif map_id == 3:
            self.map_3()
        elif map_id == 4:
            self.map_4()
        elif map_id == 5:
            self.map_5()
        elif map_id == 22:
            self.map_2_2()
        elif map_id == 6:
            self.map_6()
        elif map_id == 7:
            self.map_7()
        elif map_id == 8:
            self.map_8()
        elif map_id == 100:
            self.from_json()

    def map_1(self):
        """Simple warehouse like, l:13, r:1-4
        """
        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 5, 5, 7, 7, 9, 9, 11, 11]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*2
        yc2 = yc1 + [y+6 for y in yc1]

        self.x_obst = xc2
        self.y_obst = yc2

        # robots
        self.robot_count = 4
        self.heading = [0.0, 0.0, 0.0, 0.0]
        self.xs = [1, 12, 10, 4]
        self.ys = [3, 10, 1, 12]
        self.xt = [10, 4, 4, 10]
        self.yt = [10, 4, 10, 4]

    def map_2(self):
        """warehouse map, l:28, r:1-28
        """

        # area
        lim = 28
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 3, 5, 5, 5, 7, 7, 7, 9, 9, 9, 11, 11, 11]
        yc1 = [3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5]

        xc1 = [x+1 for x in xc1]
        yc1 = [y+1 for y in yc1]

        xc2 = xc1*4
        yc2 = yc1 + [y+6 for y in yc1] + [y+12 for y in yc1] + [y+18 for y in yc1]

        xc3 = [x+12 for x in xc2]
        yc3 = yc2

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        self.robot_count = self.nr
        self.heading = [0 for i in range(self.robot_count)]

        xy = [[[1, 4], [21, 14]], [[25, 4], [4, 14]], [[5, 7], [1, 12]],
              [[20, 1], [5, 23]], [[5, 1], [21, 23]], [[12, 1], [12, 25]],
              [[1, 14], [12, 19]], [[2, 19], [24, 19]], [[4, 19], [21, 19]],
              [[1, 16], [25, 16]], [[8, 1], [8, 25]], [[1, 11], [24, 14]],
              [[15, 4], [6, 19]], [[2, 1], [25, 23]], [[24, 1], [1, 24]],
              [[6, 9], [17, 14]], [[21, 4], [6, 14]], [[25, 18], [10, 14]],
              [[10, 1], [10, 19]], [[4, 1], [4, 25]], [[10, 9], [24, 9]],
              [[17, 4], [15, 23]], [[21, 9], [17, 19]], [[13, 1], [13, 23]],
              [[17, 9], [15, 19]], [[19, 9], [11, 23]], [[22, 1], [6, 25]],
              [[1, 21], [23, 11]], [[17, 1], [17, 24]]]
        self.xs = [x[0][0] for x in xy]
        self.ys = [x[0][1] for x in xy]
        self.xt = [x[1][0] for x in xy]
        self.yt = [x[1][1] for x in xy]

    def map_2_2(self):
        """Map2 with only two robot, l:28, r:2
        """

        # area
        lim = 28
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 3, 5, 5, 5, 7, 7, 7, 9, 9, 9, 11, 11, 11]
        yc1 = [3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5]

        xc1 = [x+1 for x in xc1]
        yc1 = [y+1 for y in yc1]

        xc2 = xc1*4
        yc2 = yc1 + [y+6 for y in yc1] + [y+12 for y in yc1] + [y+18 for y in yc1]

        xc3 = [x+12 for x in xc2]
        yc3 = yc2

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        self.robot_count = 2
        self.heading = [0 for i in range(self.robot_count)]

        xy = [[[1, 4], [21, 14]], [[25, 4], [4, 14]], [[5, 7], [1, 12]],
              [[20, 1], [5, 23]], [[5, 1], [21, 23]], [[12, 1], [12, 25]],
              [[1, 14], [12, 19]], [[2, 19], [24, 19]], [[4, 19], [21, 19]],
              [[1, 16], [25, 16]], [[8, 1], [8, 25]], [[1, 11], [24, 14]],
              [[15, 4], [6, 19]], [[2, 1], [25, 23]], [[24, 1], [1, 24]],
              [[6, 9], [17, 14]], [[21, 4], [6, 14]], [[25, 18], [10, 14]],
              [[10, 1], [10, 19]], [[4, 1], [4, 25]], [[10, 9], [24, 9]],
              [[17, 4], [15, 23]], [[21, 9], [17, 19]], [[13, 1], [13, 23]],
              [[17, 9], [15, 19]], [[19, 9], [11, 23]], [[22, 1], [6, 25]],
              [[1, 21], [23, 11]], [[17, 1], [17, 24]]]

        xy = xy[7:9]
        self.xs = [x[0][0] for x in xy]
        self.ys = [x[0][1] for x in xy]
        self.xt = [x[1][0] for x in xy]
        self.yt = [x[1][1] for x in xy]

    def map_3(self):
        """M* Paper Map, l:32, r:1-20
        """

        # area
        lim = 32
        self.lim = lim
        self.x_min = 1
        self.y_min = 1
        self.x_max = lim
        self.y_max = lim

        # data
        oo = [[2, 4, 5, 8, 12, 20, 21, 29, 30, 32], [3, 6, 7, 8, 10, 12, 27, 29, 32],
              [4, 9, 14, 15, 19, 27, 30], [13, 21, 23, 24, 27, 28, 30, 32],
              [1, 3, 12, 15, 17, 28], [6, 30], [2, 14, 15, 19, 21, 23, 24, 26, 30],
              [1, 3, 4, 9, 11, 12, 15, 20, 24, 28, 29, 32],
              [7, 10, 19, 30, 31, 32],
              [3, 11, 16, 17, 20, 21, 22, 28],
              [1, 2, 8, 10, 17, 22, 30],
              [8, 9, 11, 14, 17, 18, 20],
              [5, 9, 11, 19, 24, 25, 26, 27, 29, 32],
              [8, 13, 14, 18, 19, 21, 23, 29],
              [1, 10, 12, 15, 18, 27, 30],
              [8, 9, 12, 17, 18, 21, 27, 30],
              [1, 2, 11, 12, 13, 14, 24, 25],
              [1, 2, 4, 6, 10, 12, 26, 31, 32],
              [4, 5, 9, 11, 28],
              [7, 20], [2, 6, 8, 23, 29, 32], [3, 6, 9, 11, 23, 30],
              [32], [1, 7, 12, 24], [11, 16, 17, 21, 22, 23],
              [1, 6, 22, 24, 28], [5, 14, 15, 24, 27, 29],
              [2, 13, 17, 20, 25, 28, 30],
              [4, 16, 17], [1, 2, 6, 7, 10, 15, 20, 30],
              [4, 6, 12, 17, 18, 21, 23, 25, 26, 27, 29],
              [9, 15, 18, 25, 26, 28, 30, 31, 21]]

        r1 = [[11, 16], [17, 1]]
        r2 = [[24, 1], [32, 27]]
        r3 = [[26, 1], [14, 21]]
        r4 = [[1, 2], [23, 9]]
        r5 = [[2, 2], [31, 25]]
        r6 = [[7, 3], [25, 19]]
        r7 = [[23, 3], [8, 32]]
        r8 = [[8, 4], [13, 31]]
        r9 = [[24, 15], [14, 4]]
        r10 = [[26, 5], [2, 6]]
        r11 = [[16, 6], [1, 25]]
        r12 = [[17, 6], [2, 8]]
        r13 = [[2, 26], [3, 7]]
        r14 = [[7, 7], [13, 9]]
        r15 = [[15, 17], [8, 7]]
        r16 = [[27, 24], [16, 7]]
        r17 = [[22, 14], [25, 7]]
        # r18 = [[6, 9], []]
        r19 = [[1, 16], [14, 9]]
        r20 = [[22, 27], [15, 9]]
        r21 = [[27, 19], [18, 9]]
        r22 = [[2, 10], [20, 26]]
        # r23 = [[12, 10], []]

        # r24 = [[], []]
        # r25 = [[], []]

        # obstacles data
        oxy = []
        for i, o in enumerate(oo):
            for oi in o:
                oxy.append([oi, i+1])
        ox = [o[0] for o in oxy]
        oy = [o[1] for o in oxy]

        # robots data
        rr = [r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12, r13, r14, r15, r16, r17, r19, r20, r21, r22]
        xs = [r[0][0] for r in rr]
        ys = [r[0][1] for r in rr]
        xt = [r[1][0] for r in rr]
        yt = [r[1][1] for r in rr]

        # obstacles
        self.x_obst = ox  # ox []
        self.y_obst = oy  # oy []

        # robots
        self.robot_count = self.nr
        self.heading = [0 for i in range(self.robot_count)]
        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt

    def map_4(self):
        """l:4, free, 4:2
        """

        # area
        lim = 3
        self.lim = lim
        self.x_min = 1
        self.y_min = 1
        self.x_max = lim
        self.y_max = lim

        # obstacles
        self.x_obst = []
        self.y_obst = []

        # robots
        self.robot_count = 2
        self.heading = [0.0, 0.0]
        self.xs = [1, 3]
        self.ys = [1, 1]
        self.xt = [1, 3]
        self.yt = [3, 3]

    def map_5(self):
        """l: 3, free, random
        """

        #
        self.method = "node"  # coords

        # area
        lim = 2
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1
        self.node_count = self.nx*self.ny

        # rnd_inds = np.random.permutation(self.node_count)
        # print(rnd_inds)

        rnd_inds_1 = [8, 4, 1, 0, 3, 2, 6]
        rnd_inds_2 = [4, 3, 1, 7, 0, 6, 2]

        rnd_inds_1.extend(rnd_inds_2)
        rnd_inds = rnd_inds_1

        # obstacles
        obst_count = 0
        self.x_obst = []
        self.y_obst = []

        # robots
        robot_count = self.nr
        self.robot_count = robot_count
        self.heading = [0.0 for i in range(robot_count)]
        self.s_nodes = [rnd_inds[i] for i in range(robot_count)]
        self.g_nodes = [rnd_inds[i] for i in range(robot_count, 2*robot_count)]

    def map_6(self):
        """l: 8, free, random
        """

        #
        self.method = "node"  # coords

        # area
        lim = 7
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1
        self.node_count = self.nx*self.ny

        # rnd_inds = np.random.permutation(self.node_count)
        # print(rnd_inds)
        # print()
        # self.to_array(rnd_inds.__str__())

        # rnd_inds = np.random.permutation(self.node_count)
        # print(rnd_inds)

        rnd_inds_1 = [
            44, 63, 43, 34, 4, 1, 47, 28, 0, 42, 50, 40, 37, 10, 21, 27, 29, 6, 15, 23, 61, 22, 48, 49, 16, 25, 45, 35,
            41, 30, 58, 39, 52, 17, 11, 31, 62, 24, 5, 54, 26, 53, 19, 20, 13, 51, 3, 9, 38, 33, 57, 56, 32, 36, 55,
            60, 59, 14, 8, 46, 12, 18, 2, 7]
        rnd_inds_2 = [
            13, 3, 63, 7, 5, 10, 16, 50, 43, 22, 36, 40, 6, 52, 51, 28, 12, 32, 4, 34, 9, 45, 20, 35, 46, 17, 57, 38,
            47, 61, 62, 55, 39, 29, 0, 58, 41, 18, 60, 11, 37, 48, 54, 19, 1, 53, 49, 59, 14, 56, 15, 42, 31, 2, 21,
            24, 8, 23, 27, 44, 30, 26, 33, 25]

        rnd_inds_1.extend(rnd_inds_2)
        rnd_inds = rnd_inds_1

        # obstacles
        obst_count = 0
        self.x_obst = []
        self.y_obst = []

        # robots
        robot_count = self.nr
        self.robot_count = robot_count
        self.heading = [0.0 for i in range(robot_count)]
        self.s_nodes = [rnd_inds[i] for i in range(robot_count)]
        self.g_nodes = [rnd_inds[i] for i in range(robot_count, 2*robot_count)]

    def map_7(self):
        """l: 32, with 20% obstacles, random
        Based on OD Paper
        """

        #
        self.method = "node"  # coords

        # area
        lim = 32
        self.lim = lim
        self.x_min = 1
        self.y_min = 1
        self.x_max = lim
        self.y_max = lim
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1
        self.node_count = self.nx*self.ny  # 1024

        #
        rnd_inds = np.random.permutation(self.node_count)
        rnd_inds = [int(r) for r in rnd_inds]

        # obstacles
        obst_count = 200
        self.obst_count = obst_count
        self.obst_nodes = [rnd_inds[i] for i in range(obst_count)]

        # robots
        robot_count = int((self.node_count-obst_count)/2) - 1
        self.robot_count = robot_count
        self.heading = [0.0 for i in range(robot_count)]
        self.s_nodes = [rnd_inds[i] for i in range(obst_count, obst_count+robot_count)]
        self.g_nodes = [rnd_inds[i] for i in range(obst_count+robot_count, obst_count+2*robot_count)]

        # save model as json file
        name = "model_32x32_i" + str(self.ind) + ".json"
        model_path = "/home/piotr/dev/MRPP/MRPP-Py/zMethod_Handler/Models/"
        model_name = os.path.join(model_path, name)
        with open(model_name, "w") as f:
            json.dump(self.__dict__, f)

    def map_8(self):
        """l: 32, with 20% obstacles, random
        Based on OD Paper
        """

        #
        self.method = "node"  # coords

        # area
        lim = 34
        self.lim = lim
        self.x_min = 1
        self.y_min = 1
        self.x_max = 30
        self.y_max = 34
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1
        self.node_count = self.nx*self.ny  # 1024

        #
        rnd_inds = np.random.permutation(self.node_count)
        rnd_inds = [int(r) for r in rnd_inds]

        # obstacles
        obst_count = int(.2 * self.node_count)
        self.obst_count = obst_count
        self.obst_nodes = [rnd_inds[i] for i in range(obst_count)]

        # robots
        robot_count = int((self.node_count-obst_count)/2) - 1
        self.robot_count = robot_count
        self.heading = [0.0 for i in range(robot_count)]
        self.s_nodes = [rnd_inds[i] for i in range(obst_count, obst_count+robot_count)]
        self.g_nodes = [rnd_inds[i] for i in range(obst_count+robot_count, obst_count+2*robot_count)]

        # save model as json file
        name = "model_30x34_i" + str(self.ind) + ".json"
        model_path = "/home/piotr/dev/MRPP/MRPP-Py/zMethod_Handler/Models/Models_30x34_obst20_1"
        model_name = os.path.join(model_path, name)
        with open(model_name, "w") as f:
            json.dump(self.__dict__, f)

    def from_json(self):

        nr = self.nr
        c_model_path = self.model_path

        if not c_model_path:
            name = "model_32x32_n1.json"
            model_path = "/home/piotr/dev/MRPP/MRPP-Py/zMethod_Handler/Models/"
            c_model_path = os.path.join(model_path, name)

        with open(c_model_path, "r") as f:
            model = json.load(f)

        #
        self.method = model["method"]

        self.lim = model["lim"]
        self.x_min = model["x_min"]
        self.y_min = model["y_min"]
        self.x_max = model["x_max"]
        self.y_max = model["y_max"]

        self.obst_count = model["obst_count"]
        self.robot_count = nr  # model["robot_count"]
        self.heading = model["heading"][:nr+1]

        if self.method == "coords":
            self.x_obst = model["x_obst"]
            self.y_obst = model["y_obst"]
            self.xs = model["xs"][:nr+1]
            self.ys = model["ys"][:nr+1]
            self.xt = model["xt"][:nr+1]
            self.yt = model["yt"][:nr+1]
        elif self.method == "node":
            self.obst_nodes = model["obst_nodes"]
            self.s_nodes = model["s_nodes"][:nr+1]
            self.g_nodes = model["g_nodes"][:nr+1]

    def to_array(self, a):
        b = a[1:len(a)-1].split()
        b = [int(j) for j in b]
        print(b)


if __name__ == "__main__":
    for i in range(69, 100):
        mi = ModelInputs(map_id=8, nr=100, ind=i)
    #     mi = ModelInputs(map_id=7, ind=i)
    # # mi.from_json()
