import os
import sys

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))

# 
from EPEAStar.epeas_multi import EPEAstarMulti
from EPEAStar.epeas_multi_abst import EPEAstarMultiAbst

from common.evaluate import Evaluate
from common.results import save_plot_result
from common.create_multi_model import CreateMultiModel


# # settings ---------------------------------------------
# adj_type: 4adj or 8adj
# expand_method: random or heading
# dist_type: manhattan or euclidean
nr = 6
map_id = 5
do_plot = False  # True False
epeas_method = "normal" # normal abst
setting_result = {"mrpp": "EPEAStar", "nr": nr, "map_id": map_id, "do_plot": do_plot, "do_save": False, "plot_dyno": False, "plot_anim": False, "auto": False}
setting_result["save_path"] = "/home/piotr/dev/MRPP/MRPP-Py/zResults/Data"
setting = {'adj_type': '4adj', 'dist_type': 'manhattan', 'expand_method': 'random'}
setting_method = {"op_method": "fhr", "increase_cost": False, "after_reached": True, "k2": -1, "rc_coeff":1.0, "max_time": 60}  # Basic - optimal - very slow ***
# setting_method = {"op_method": "fr", "increase_cost": True, "after_reached": False, "k2": -1, "do_caop": False, "do_cag": False, "rc_coeff":1.0, "max_time": 60} # Basic Fast - suboptimal - very fast
# fc, fr, fpc, fhc, fpr, fhr

setting_result["id"] = "2"
if len(sys.argv)>1:
    epeas_method = sys.argv[0]
    setting_result["mrpp"] = "EPEAStarAbst"
    setting_result["id"] = "2.1"

print(" ==========================" + setting_result["mrpp"] + "========================== " )

# ---------------------------------------------------------

# model
model = CreateMultiModel(setting, map_id=map_id, nr=nr, has_dynamic_obsts=False, use_rnd=False)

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
