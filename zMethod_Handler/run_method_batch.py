import os
import csv
import time
import pandas as pd
import multiprocessing
from common.evaluate import Evaluate, init_record
from common.update_settings import update_settings
from common.create_multi_model import CreateMultiModel


def mrpp(MRPP_Method, setting_model, setting_result, setting_method, model_path, nr):
    model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=nr, model_path=model_path)
    mrpp_obj = MRPP_Method(model, setting_method)
    eval = Evaluate(mrpp_obj, setting_result, setting_method)


def run_method_batch(MRPP_Method, Method_name, Method_path, Method_id):

    # setting
    auto = None
    just_one = False
    setting_result, setting_model, setting_method = update_settings(just_one, auto, Method_name, Method_id)

    #
    sleep_time = 1
    timeout_s = setting_method["max_time"]

    # save_path
    save_base_path = os.path.join(Method_path, "Results")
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
                writer.writerow(
                    ["id", "method", "pr", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time", "total_turns",
                     "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened",
                     "n_final_open", "n_closed"])

            # init record
            init_record(setting_result, setting_method)

            # model id loop
            # for i in range(min_ind, max_ind+1):
            for i in  [1,14,17,27,29,31,35,37,38,39,40,42,43,44,45,46,47,48,49]:

                print(i)
                setting_result["problem"] = i
                model_path = model_base_path + str(i) + ".json"

                # mrpp
                p = multiprocessing.Process(target=mrpp, name="myTarget", args=(
                    MRPP_Method, setting_model, setting_result, setting_method, model_path, nr))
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
