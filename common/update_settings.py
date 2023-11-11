import os
import json


def update_settings(just_one, auto, mrpp_name, mrpp_id, setting_path=None):

    setting_path = setting_path
    if not setting_path:
        setting_path = "/home/piotr/dev/MRPP/MRPP-Py/zMethod_Handler/Settings/"

    if just_one:
        if auto:
            setting_file = "settings.json"
        else:
            setting_file = "settings_batch.json"
    else:
        setting_file = "settings_batch.json"

    setting_full_path = os.path.join(setting_path, setting_file)
    with open(setting_full_path, 'r') as f:
        settings = json.load(f)

    setting_result = settings["setting_result"]
    setting_model = settings["setting_model"]
    setting_method = settings["setting_method"]
    setting_result["mrpp"] = mrpp_name
    setting_result["id"] = mrpp_id

    if just_one:
        if auto:
            save_name = "map" + str(setting_result["map_id"]) + "-"
            save_name = save_name + "nr" + str(setting_result["nr"]) + "-"
            save_name = save_name + setting_method["op_method"] + ".csv"
            setting_result["save_name"] = save_name
        else:
            save_name = "results_all.csv"
        setting_result["save_name"] = save_name

    print(" ==========================" + setting_result["mrpp"] + "========================== ")

    return setting_result, setting_model, setting_method
