import os
import sys
import json
import csv

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))

from common.evaluate import Evaluate
from common.save_plot_result import save_plot_result
from common.update_settings import update_settings
from common.create_multi_model import CreateMultiModel

from AstarMulti.astar_multi_c import AstarMulti
from PEAStar.peas_multi_c import PEAstarMulti
from EPEAStar.epeas_multi import EPEAstarMulti
from EPEAStarAbst.epeas_multi_abst import EPEAstarMultiAbst
from MStar.mstar_h3_all import Mstar
from OD.asm_od import AstarMultiOD
from SID.sid import IDGroups as SID_M
from EID.eid import IDGroups as EID_M
from ODEID.eid import IDGroups as ODEID_M
from ICTS_B.icts import ICTS
from ICTS_B_ID.eid import IDGroups as ICTS_B_ID_M
from ICTS_E_ID.eid import IDGroups as ICTS_E_ID_M
from CBS.cbs import CBS

base_path_ = os.path.join(script_directory, '..')

methods_md = {"AstarMulti":  0, "PEAStar":  1, "EPEAStar":  2, "EPEAStarAbst":  2.1, "MStar":  3,
              "OD":  4, "SID":  5, "EID":  6, "ODEID":  7, "ICTS_B":  8, "ICTS_B_ID":  8.1, 
              "ICTS_E_ID":  8.2, "CBS":  9}

fields = ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time", "total_turns",
                       "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened",
                       "n_final_open", "n_closed"]

def run_method_auto(MRPP_Method, Method_name, Method_path, Method_id):
    
    # setting
    auto = True
    just_one = True
    setting_result, setting_model, setting_method = update_settings(just_one, auto, Method_name, Method_id)

    # model
    model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=setting_result["nr"])

    # MRPP_Method
    mrpp_obj = MRPP_Method(model, setting_method)

    # Evaluate
    # print("evaluation")
    eval = Evaluate(mrpp_obj, setting_result, setting_method)

    # results - save and plot
    save_plot_result(model, eval, setting_result, setting_method)


def run_autoh(Method_name=None, base_path=None):

    MRPP_Method = None
    Method_path = None
    Method_name = Method_name

    global methods_md
    global base_path_
    if base_path:
        base_path_ = base_path

    if Method_name == "AstarMulti":
        MRPP_Method = AstarMulti
    elif Method_name == "PEAStar":
        MRPP_Method = PEAstarMulti
    elif Method_name == "EPEAStar":
        MRPP_Method = EPEAstarMulti
    elif Method_name == "EPEAStarAbst":
        MRPP_Method = EPEAstarMultiAbst
    elif Method_name == "MStar":
        MRPP_Method = Mstar
    elif Method_name == "OD":
        MRPP_Method = AstarMultiOD
    elif Method_name == "SID":
        MRPP_Method = SID_M
    elif Method_name == "EID":
        MRPP_Method = EID_M
    elif Method_name == "ODEID":
        MRPP_Method = ODEID_M
    elif Method_name == "ICTS_B":
        MRPP_Method = ICTS
    elif Method_name == "ICTS_B_ID":
        MRPP_Method = ICTS_B_ID_M
    elif Method_name == "ICTS_E_ID":
        MRPP_Method = ICTS_E_ID_M
    elif Method_name == "CBS":
        MRPP_Method = CBS
    else:
        raise("No Standard Method")


    # 
    setting_path = os.path.join(base_path_, "zMethod_Handler/Settings/settings.json")
    with open(setting_path, 'r') as f:
            settings = json.load(f)
    setting_result = settings["setting_result"]
    setting_method = settings["setting_method"]
    f_name = "map" + str(setting_result["map_id"]) + "-"
    f_name = f_name + "nr" + str(setting_result["nr"]) + "-"
    f_name = f_name + setting_method["op_method"] + ".csv"
    filename = os.path.join(setting_result["save_path"], f_name)
    with open(filename, 'w+', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(fields)

    # 
    Method_path = os.path.join(base_path_, Method_name+"/")
    run_method_auto(MRPP_Method, Method_name, Method_path, methods_md[Method_name])


if __name__ == "__main__":
    
    run_autoh(Method_name="CBS")

    # 
    # for k, v in methods_md.items():
    #     run_autoh(Method_name=k)

