import numpy as np

def add_points(xs, nwp):
    new_xs = []
    for i in range(len(xs)-1):
        dx = xs[i+1] - xs[i]
        t_xs = np.linspace(xs[i], xs[i+1], num=nwp)
        np.delete(t_xs, -1)
        new_xs.extend(t_xs)
    new_xs.append(xs[-1])
    return new_xs

def create_intermediate_points(sols):
    l = 0.5
    nwp = 10

    new_xss = []
    new_yss = []

    for sol in sols:
        new_xs = add_points(sol.x, sol)
        new_ys = add_points(sol.y, sol)
        new_xss.append(new_xs)
        new_yss.append(new_ys)



xs = list(range(10+1))
new_xs = add_points(xs, nwp)
print(new_xs)
