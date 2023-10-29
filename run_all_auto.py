import os
import csv
import json
import subprocess
import multiprocessing
import time


def myTarget(method):
    os.system("python3 " + method)


# # settings ------------------------------------------------------------------------------

setting_path = "/home/piotr/dev/MRPP/MRPP-Py/settings.json"
with open(setting_path, 'r') as f:
    settings = json.load(f)

setting_result = settings["setting_result"]
setting_model = settings["setting_model"]
setting_method = settings["setting_method"]
name = "map" + str(setting_result["map_id"]) + "-"
name = name + "nr" + str(setting_result["nr"]) + "-"
name = name + setting_method["op_method"] + ".csv"

# ------------------------------------------------------------------------------------------

filename = os.path.join(setting_result["save_path"], name)
with open(filename, 'w+', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(["id", "method", "succ", "max_indep", "max_steps", "total_steps", "proc_time", "n_expanded_1",
                     "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened", "n_final_open", "n_closed"])

#
path_AStarMulti = "/home/piotr/dev/MRPP/MRPP-Py/AstarMulti/run_auto.py"
path_PEAStar = "/home/piotr/dev/MRPP/MRPP-Py/PEAStar/run_auto.py"
path_EPEAStar = "/home/piotr/dev/MRPP/MRPP-Py/EPEAStar/run_auto.py"
path_EPEAStar_abst = "/home/piotr/dev/MRPP/MRPP-Py/EPEAStar/run_auto.py" + " " + "abst"
path_AstarMultiOD = "/home/piotr/dev/MRPP/MRPP-Py/OD/run_auto.py"
path_AstarMultiSID = "/home/piotr/dev/MRPP/MRPP-Py/ID/SID/run_auto.py"
path_AstarMultiEID = "/home/piotr/dev/MRPP/MRPP-Py/ID/EID/run_auto.py"
path_AstarMultiODEID = "/home/piotr/dev/MRPP/MRPP-Py/ODEID/run_auto.py"
path_MStar = "/home/piotr/dev/MRPP/MRPP-Py/MStar/run_auto.py"
path_ICTS_B = "/home/piotr/dev/MRPP/MRPP-Py/ICTS_B/run_auto.py"
path_ICTS_B_ID = "/home/piotr/dev/MRPP/MRPP-Py/ICTS_B_ID/run_auto.py"
path_ICTS_E_ID = "/home/piotr/dev/MRPP/MRPP-Py/ICTS_E_ID/run_auto.py"
path_CBS = "/home/piotr/dev/MRPP/MRPP-Py/CBS/run_auto.py"

methods = [path_AStarMulti, path_PEAStar, path_EPEAStar, path_EPEAStar_abst, path_AstarMultiOD,
           path_AstarMultiSID, path_AstarMultiEID, path_AstarMultiODEID, path_MStar, path_ICTS_B, path_ICTS_B_ID, path_ICTS_E_ID, path_CBS]


# ------------------------------------------------------------------------------------------

sleep_time = 1
timeout_s = 40

for i, method in enumerate(methods):
    p = multiprocessing.Process(target=myTarget, name="myTarget", args=[method])
    p.start()
    start_time = time.process_time()
    t_stop = 0
    dt = 0

    while p.is_alive():
        if dt > timeout_s:
            p.kill()
            break
        time.sleep(sleep_time)
        t_stop += (time.process_time() + sleep_time)
        dt = t_stop - start_time
        # print(i, round(dt, 2), " -- ")

    while p.is_alive():
        p.kill()
        time.sleep(sleep_time)
        # print(i, " ---- ")

    p.kill()
    p.close()

    # p.join()
    # print(i, " ------------ ")

# ------------------------------------------------------------------------------------------
#
# os.system("python3 " + path_AStarMulti)
# os.system("python3 " + path_PEAStar)
# os.system("python3 " + path_EPEAStar)
# os.system("python3 " + path_EPEAStar + " " + "abst")
# os.system("python3 " + path_AstarMultiOD)
# os.system("python3 " + path_AstarMultiSID)
# os.system("python3 " + path_AstarMultiEID)
# os.system("python3 " + path_AstarMultiODEID)
# os.system("python3 " + path_MStar)
# os.system("python3 " + path_ICTS_B)
# os.system("python3 " + path_ICTS_B_ID)
# os.system("python3 " + path_ICTS_E_ID)
# os.system("python3 " + path_CBS)
