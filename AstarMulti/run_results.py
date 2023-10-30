import os
import sys
import csv
import time
import pandas as pd
import multiprocessing

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))

# astar_multi_closed - astar_multi
from AstarMulti.astar_multi_c import AstarMulti
from common.evaluate import Evaluate, init_record
from common.results import save_plot_result
from common.update_settings import update_settings
from common.create_multi_model import CreateMultiModel

auto = None
just_one = False
setting_result, setting_model, setting_method = update_settings(just_one, auto, "AstarMulti", 0)

# MRPP --------------------------------------------------------------------------------------------
if just_one: # setting_model["just_one"]:

    # model
    model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=setting_result["nr"])
    
    # AstarMulti
    mrpp_obj = AstarMulti(model, setting_method)

    # Evaluate
    # print("evaluation")
    eval = Evaluate(mrpp_obj, setting_result, setting_method)

    # results - save and plot
    save_plot_result(model, eval, setting_result, setting_method)


# -------------------------------------------------------------------------------------------------------
# MRPP run for different models and number of robots -----------------------------------------------

sleep_time = 1
timeout_s = setting_method["max_time"]

def mrpp(setting_model, setting_result, setting_method, model_path):
    model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=nr, model_path=model_path)
    mrpp_obj = AstarMulti(model, setting_method)
    eval = Evaluate(mrpp_obj, setting_result, setting_method)

# save_path
save_base_path = os.path.join(script_directory, "Results")
save_base_path = os.path.join(save_base_path, setting_model["model_folder_name"])
save_base_path = os.path.join(save_base_path, setting_method["op_method"])

if not setting_model["just_one"]:

    # model_path
    model_base_path = os.path.join(setting_model["model_dir"], setting_model["model_folder_name"])
    model_base_path = os.path.join(model_base_path, setting_model["model_base_name"])

    n_robots = list(range(setting_model["min_n_robots"], setting_model["max_n_robots"], 5))
    min_ind = setting_model["model_min_id"]
    max_ind = setting_model["model_max_id"]
    
    # nr loop
    for nr in n_robots:
        # 
        setting_result["nr"] = nr
        setting_result["save_path"] = save_base_path
        setting_result["save_name"] = "n_" + str(nr) + ".csv"
        prev_save_name = "n_" + str(nr-5) + ".csv"
        new_save_name = "n_" + str(nr) + ".csv"
        prev_save_name = "n_" + str(nr-5) + ".csv"
        new_save_name = "n_" + str(nr) + ".csv"

        # 
        if nr > 5:
            prev_nr = nr - 5
            prev_save_path = os.path.join(save_base_path, prev_save_name)
            new_save_path = os.path.join(save_base_path, new_save_name)
            prev_df = pd.read_csv(prev_save_path)
            if prev_df.shape[0] <= 1:
                prev_df.to_csv(new_save_path, index=False)
                continue
        # 
        filename = os.path.join(setting_result["save_path"], setting_result["save_name"])
        with open(filename, 'w+', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time", "n_expanded_1",
                            "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened", "n_final_open", "n_closed"])
        
        # init record 
        init_record(setting_result, setting_method)

        # model id loop
        for i in range(min_ind, max_ind+1):
            model_path = model_base_path + str(i) + ".json"

            # mrpp
            p = multiprocessing.Process(target=mrpp, name="myTarget", args=(setting_model, setting_result, setting_method, model_path))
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

            while p.is_alive():
                p.kill()
                time.sleep(sleep_time)

            p.kill()
            p.close()

             
