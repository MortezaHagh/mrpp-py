import os
import sys

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))

# peas_multi - peas_multi_c
from PEAStar.peas_multi_c import PEAstarMulti
from common.evaluate import Evaluate
from common.save_plot_result import save_plot_result
from common.update_settings import update_settings
from common.create_multi_model import CreateMultiModel

# setting
auto = True
just_one = True
setting_result, setting_model, setting_method = update_settings(just_one, auto, "PEAStar", 1)

# ---------------------------------------------------------

# model
model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=setting_result["nr"])

# PEAstarMulti
mrpp_obj = PEAstarMulti(model, setting_method)

# ----------------------------------------------------------

# Evaluate
# print("evaluation")
eval = Evaluate(mrpp_obj, setting_result, setting_method)

# results - save and plot
save_plot_result(model, eval, setting_result, setting_method)
