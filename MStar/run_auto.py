import os
import sys
import json

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))

# simple_astars - mstar_h2_ - mstar_h2_all - mstar_h3_all - mstar_h4_all
from MStar.mstar_h3_all import Mstar
from common.evaluate import Evaluate
from common.results import save_plot_result
from common.collision_check import collision_check
from common.create_multi_model import CreateMultiModel

# # settings ---------------------------------------------
setting_path = "/home/piotr/dev/MRPP/MRPP-Py/zResults/Settings/settings.json"
with open(setting_path, 'r') as f:
    settings = json.load(f)

setting_result = settings["setting_result"]
setting_model = settings["setting_model"]
setting_method = settings["setting_method"]
setting_result["mrpp"] = "MStar"

print(" ==========================" + setting_result["mrpp"] + "========================== " )

# ---------------------------------------------------------

# model
model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=setting_result["nr"], has_dynamic_obsts=False, use_rnd=False)

# Mstar
mrpp_obj = Mstar(model, setting_method)

# ---------------------------------------------------------

# Evaluate
print("evaluation")
eval = Evaluate(mrpp_obj, setting_result, setting_method)
eval.is_col = collision_check(eval.paths)

# results - save and plot
save_plot_result(model, eval, setting_result, setting_method)
