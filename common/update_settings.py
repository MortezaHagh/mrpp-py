import json

def update_settings(just_one, auto, mrpp_name, mrpp_id):

    if just_one:
        if auto:
            setting_path = "/home/piotr/dev/MRPP/MRPP-Py/settings.json"
        else:
            setting_path = "/home/piotr/dev/MRPP/MRPP-Py/settings_run.json"
    else:
        setting_path = "/home/piotr/dev/MRPP/MRPP-Py/settings_results.json"

    with open(setting_path, 'r') as f:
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

    print(" ==========================" + setting_result["mrpp"] + "========================== " )

    return setting_result, setting_model, setting_method