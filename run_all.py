import os
import csv

# 
filename = "/home/piotr/dev/MRPP/MHMRPP/result.csv"
with open(filename, 'w+', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["method", "max_steps", "total_steps", "proc_time", "n_expanded_1", "n_expanded_2", "n_opened", "n_reopened", "n_final_open"])

# 
path_AStar = "/home/piotr/dev/MRPP/MHMRPP/AstarMulti/run.py"
path_PEAStar = "/home/piotr/dev/MRPP/MHMRPP/MStar/run.py"
path_MStar = "/home/piotr/dev/MRPP/MHMRPP/EPEAStar/run.py"

os.system("python3 " + path_AStar)
os.system("python3 " + path_PEAStar)
os.system("python3 " + path_MStar)

