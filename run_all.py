import os
import csv

#
filename = "/home/piotr/dev/MRPP/MRPP-Py/zResults/Data/results_all.csv"
with open(filename, 'w+', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(["id", "method", "succ", "max_indep", "max_steps", "total_steps", "proc_time", "n_expanded_1",
                    "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened", "n_final_open", "n_closed"])

#
path_AStarMulti = "/home/piotr/dev/MRPP/MRPP-Py/AstarMulti/run.py"
path_PEAStar = "/home/piotr/dev/MRPP/MRPP-Py/PEAStar/run.py"
path_EPEAStar = "/home/piotr/dev/MRPP/MRPP-Py/EPEAStar/run.py"
path_AstarMultiOD = "/home/piotr/dev/MRPP/MRPP-Py/OD/run.py"
path_AstarMultiSID = "/home/piotr/dev/MRPP/MRPP-Py/ID/SID/run.py"
path_AstarMultiEID = "/home/piotr/dev/MRPP/MRPP-Py/ID/EID/run.py"
path_AstarMultiODEID = "/home/piotr/dev/MRPP/MRPP-Py/ODEID/run.py"
path_MStar = "/home/piotr/dev/MRPP/MRPP-Py/MStar/run.py"
path_ICTS_B = "/home/piotr/dev/MRPP/MRPP-Py/ICTS_B/run.py"
path_ICTS_B_ID = "/home/piotr/dev/MRPP/MRPP-Py/ICTS_B_ID/run.py"
path_ICTS_E_ID = "/home/piotr/dev/MRPP/MRPP-Py/ICTS_E_ID/run.py"
path_CBS = "/home/piotr/dev/MRPP/MRPP-Py/CBS/run.py"

#
os.system("python3 " + path_AStarMulti)
os.system("python3 " + path_PEAStar)
os.system("python3 " + path_EPEAStar)
os.system("python3 " + path_EPEAStar + " " + "abst")
os.system("python3 " + path_AstarMultiOD)
os.system("python3 " + path_AstarMultiSID)
os.system("python3 " + path_AstarMultiEID)
os.system("python3 " + path_AstarMultiODEID)
os.system("python3 " + path_MStar)
os.system("python3 " + path_ICTS_B)
os.system("python3 " + path_ICTS_B_ID)
os.system("python3 " + path_ICTS_E_ID)
os.system("python3 " + path_CBS)
