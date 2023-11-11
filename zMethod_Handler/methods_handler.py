import os
import sys
import csv
import json
import pandas as pd
from run_batch import run_batch
from process_resutls import compute_mean_results


class ManageMethods:
    def __init__(self):

        # preallocation
        self.mean_fields = None
        self.mean_datas = []
        self.data_frames = []
        self.csv_data_paths = []

        # methods and fields
        self.method_names = ["AstarMulti", "PEAStar", "EPEAStar", "EPEAStarAbst", "MStar",
                             "OD", "SID", "EID", "ODEID", "ICTS_B", "ICTS_B_ID", "ICTS_E_ID", "CBS"]

        self.fields = ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time",
                       "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened",
                       "n_final_open", "n_closed"]

        # paths
        script_path = os.path.dirname(os.path.abspath(sys.argv[0]))
        base_path = os.path.join(script_path, "../")
        self.setting_path = os.path.join(script_path, "Settings/settings.json")
        self.setting_batch_path = os.path.join(script_path, "Settings/settings_batch.json")
        self.script_path = script_path
        self.base_path = base_path

        self.methods_md = {
            "AstarMulti": {"id": 0,     "path": os.path.join(base_path, "AstarMulti/")},
            "PEAStar": {"id": 1,        "path": os.path.join(base_path, "PEAStar/")},
            "EPEAStar": {"id": 2,       "path": os.path.join(base_path, "EPEAStar/")},
            "EPEAStarAbst": {"id": 2.1, "path": os.path.join(base_path, "EPEAStarAbst/")},
            "MStar": {"id": 3,          "path": os.path.join(base_path, "MStar/")},
            "OD": {"id": 4,             "path": os.path.join(base_path, "OD/")},
            "SID": {"id": 5,            "path": os.path.join(base_path, "SID/")},
            "EID": {"id": 6,            "path": os.path.join(base_path, "EID/")},
            "ODEID": {"id": 7,          "path": os.path.join(base_path, "ODEID/")},
            "ICTS_B": {"id": 8,         "path": os.path.join(base_path, "ICTS_B/")},
            "ICTS_B_ID": {"id": 8.1,    "path": os.path.join(base_path, "ICTS_B_ID/")},
            "ICTS_E_ID": {"id": 8.2,    "path": os.path.join(base_path, "ICTS_E_ID/")},
            "CBS": {"id": 9,            "path": os.path.join(base_path, "CBS/")}
        }

    def set_settings_batch(self):
        with open(self.setting_batch_path, 'r') as f:
            settings = json.load(f)

        self.setting_result = settings["setting_result"]
        self.setting_model = settings["setting_model"]
        self.setting_method = settings["setting_method"]
        self.results_folder = "Results"
        self.model_folder_name = self.setting_model["model_folder_name"]
        self.op_method = self.setting_method["op_method"]

    def set_settings_auto(self):
        with open(self.setting_path, 'r') as f:
            settings = json.load(f)

        self.setting_result = settings["setting_result"]
        self.setting_model = settings["setting_model"]
        self.setting_method = settings["setting_method"]

    def handler_run_batch(self):

        # self.set_settings_batch()

        # for k, v in self.methods_md.items():
        #     command = "run_batch.py"
        #     run_path = os.path.join(v["path"], command)
        #     os.system("python3 " + run_path)

        for k in self.methods_md.keys():
            run_batch(k, self.base_path)

    def run_auto(self):

        self.set_settings_auto()

        f_name = "map" + str(self.setting_result["map_id"]) + "-"
        f_name = f_name + "nr" + str(self.setting_result["nr"]) + "-"
        f_name = f_name + self.setting_method["op_method"] + ".csv"
        filename = os.path.join(self.setting_result["save_path"], f_name)

        with open(filename, 'w+', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(self.fields)

        for k, v in self.methods_md.items():
            command = "run_auto.py"
            m_path = os.path.join(self.script_path,)
            run_path = os.path.join(v["path"], command)
            os.system("python3 " + run_path)

    def process_results(self):

        self.set_settings_batch()
        temp_path = self.setting_model["model_folder_name"] + "/" + self.setting_method["op_method"]
        save_base_path = os.path.join(self.results_folder, self.setting_model["model_folder_name"])
        save_base_path = os.path.join(save_base_path, self.setting_method["op_method"])

        n_tests = 50
        nr_v = [2, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70]

        success_datas = {m: [] for m in self.method_names}
        for nr in nr_v:
            save_path = os.path.join(save_base_path, "n_"+str(nr))

            data_frames = []
            mean_datas = []
            csv_data_paths = []

            for k, v in self.methods_md.items():
                csv_file_path = os.path.join(v["path"], save_path)

                # compute mean data
                mean_fields, mean_data, data_frame = compute_mean_results(
                    filename=csv_file_path, failed=False, nr=nr, method_name=k, method_id=v["id"],
                    fields=self.fields, n_tests=n_tests)
                csv_data_paths.append(csv_file_path+".csv")
                mean_datas.append(mean_data)
                data_frames.append(data_frame)
                success_datas[k].append(mean_data[-1])

            self.csv_data_paths = csv_data_paths
            self.mean_datas = mean_datas
            self.mean_fields = mean_fields
            self.data_frames = data_frames

            # all mean data
            new_filename = "./zResults/" + temp_path + "/mean_data_n_" + str(nr)
            with open(new_filename+".csv", 'w') as csvfilew:
                csvwriter = csv.writer(csvfilew)
                csvwriter.writerow(mean_fields)
                csvwriter.writerows(mean_datas)

        # succ data
        new_filename = "./zResults/" + temp_path + "/succ_data" + ".csv"
        df = pd.DataFrame.from_dict(success_datas, orient='columns')
        new_row_indices = [str(n) for n in nr_v]
        df = df.set_index(pd.Index(new_row_indices))
        df.to_csv(new_filename)


mh = ManageMethods()
# mh.handler_run_batch()
mh.run_auto()
# mh.process_results()
