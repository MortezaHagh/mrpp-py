import numpy as np
from math import sqrt


def angle_diff(ang1, ang2):
    da = ang1-ang2
    da = np.arctan2(np.sin(da), np.cos(da))
    return da


def cal_distance(x1, y1, x2, y2, type):
    if type == 'euclidean':
        dist = sqrt((x1-x2)**2+(y1-y2)**2)
    elif type == 'manhattan':
        dist = abs(x1-x2) + abs(y1-y2)
    return dist
