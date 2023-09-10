import os
import csv

# 
filename = "/home/piotr/dev/MRPP/MRPP-Py/zResults/results_all.csv"
with open(filename, 'w+', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["method", "max_steps", "total_steps", "proc_time", "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened", "n_final_open"])

# 
path_AStar = "/home/piotr/dev/MRPP/MRPP-Py/AstarMulti/run_auto.py"
path_PEAStar = "/home/piotr/dev/MRPP/MRPP-Py/PEAStar/run_auto.py"
path_EPEAStar = "/home/piotr/dev/MRPP/MRPP-Py/EPEAStar/run_auto.py"
path_MStar = "/home/piotr/dev/MRPP/MRPP-Py/MStar/run_auto.py"

os.system("python3 " + path_AStar)
os.system("python3 " + path_PEAStar)
os.system("python3 " + path_EPEAStar)
os.system("python3 " + path_EPEAStar + " " + "abst")
os.system("python3 " + path_MStar)

