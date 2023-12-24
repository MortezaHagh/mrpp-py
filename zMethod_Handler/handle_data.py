import os
import sys
import csv
import json
import pandas as pd


def add_new_column(file_path):
    df = pd.read_csv(file_path + ".csv")
    # add a column with name "mr" to the enad of the data fram and save it in csv file
    df['HIMRPP'] = ""
    df.to_csv(file_path + "_updated.csv", index=False)


def add_folder():
    new_folder = "Models_30x34_obst20_1"
    result_folder = "Results"
    base_path = "/home/piotr/dev/MRPP/MRPP-Py/"
    method_names = ["AstarMulti", "PEAStar", "EPEAStar", "EPEAStarAbst", "MStar",
                    "OD", "SID", "EID", "ODEID", "ICTS_B", "ICTS_B_ID", "ICTS_E_ID", "CBS"]
    
    for m in method_names:
        file_path = os.path.join(base_path, m)
        file_path = os.path.join(file_path, result_folder)
        file_path = os.path.join(file_path, new_folder)
        file_path = os.path.join(file_path, "fhr")
        # add folder to dis firectory
        os.mkdir(file_path)


if __name__ == "__main__":
    # files = ["z_max_steps", "z_proc_time", "z_succ_perc", "z_total_steps"]
    # base_file_path = "/home/piotr/dev/MRPP/MRPP-Py/zResults/Paper/Models_32x32_obst20_1/fhr/"
    # for f in files:
    #     file_path = base_file_path + f
    #     add_new_column(file_path)

    add_folder()