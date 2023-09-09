import os
import sys

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))

# simple_astars - mstar
import matplotlib.pyplot as plt
from common.plottingM import Plotter
from common.create_model_multi import CreateModel

# model
model = CreateModel(map_id=3)

# plot
plot_dyno = False  # False True
plotter = Plotter(model, plot_dyno)
plt.show()
