import os
import sys
import json

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))

# 
from EPEAStar.epeas_multi import EPEAstarMulti
from EPEAStar.epeas_multi_abst import EPEAstarMultiAbst

from common.evaluate import Evaluate
from common.results import save_plot_result
from common.create_multi_model import CreateMultiModel


# # settings ---------------------------------------------
epeas_method = "normal"
setting_path = "/home/piotr/dev/MRPP/MRPP-Py/zResults/Settings/settings.json"
with open(setting_path, 'r') as f:
    settings = json.load(f)

setting_result = settings["setting_result"]
setting_model = settings["setting_model"]
setting_method = settings["setting_method"]
setting_result["mrpp"] = "EPEAStar"
setting_result["id"] = "2"

if len(sys.argv)>1:
    epeas_method = sys.argv[0]
    setting_result["mrpp"] = "EPEAStarAbst"
    setting_result["id"] = "2.1"

print(" ==========================" + setting_result["mrpp"] + "========================== " )

# ---------------------------------------------------------

# model
model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=setting_result["nr"], has_dynamic_obsts=False, use_rnd=False)

# EPEAstarMulti
if epeas_method == "normal":
    mrpp_obj = EPEAstarMulti(model, setting_method)
else:
    mrpp_obj = EPEAstarMultiAbst(model, setting_method)

# ----------------------------------------------------------

# Evaluate
print("evaluation")
eval = Evaluate(mrpp_obj, setting_result, setting_method)

# results - save and plot
save_plot_result(model, eval, setting_result, setting_method)
