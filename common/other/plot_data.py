import os
import sys
import pickle
from plottingM import Plotter
import matplotlib.pyplot as plt

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))
sys.path.append(os.path.join(script_directory, '../MStar'))

# save results
# name = 'data-1.pkl'
# save_dir = '/home/morteza/aProjects/Git/MRPP-Py/MStar/Data/' + name
save_dir = "/home/piotr/dev/MRPP/MRPP-Py/MStar/Data/Map2/data-r11-vs.pkl"
# save_dir = os.path.join(script_directory, '../MStar/Data/'+name)
print(save_dir)
with open(save_dir, 'rb') as inp:
    eval = pickle.load(inp)

# results
print("max_steps:", eval.max_steps)
print('total_steps:', eval.total_steps)
print('time:', eval.proc_time)
print('total_length:', eval.total_length)
print('total_turns:', eval.total_turns)
print('total_smoothness:', eval.total_smoothness)

plot_anim = True # False True
if not plot_anim:
    # plot
    plot_dyno = False  # False True
    plotter = Plotter(eval.model, plot_dyno)
    plotter.plot_solution(eval.paths)
    plt.show()
else:
    # animation
    plot_dyno = False  # False True
    plotter = Plotter(eval.model, plot_dyno)
    plotter.plot_anim(eval.paths)
    plotter.anim.save('sim-r11-vs.gif', fps=2)
    plt.show()
