import os
import sys

script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
sys.path.append(os.path.join(script_directory, '..'))
sys.path.append("/home/piotr/dev/MRPP/MRPP-Py")

# astar_multi_closed - astar_multi
from astar_multi_c import AstarMulti
from common.update_settings import update_settings
from common.create_multi_model import CreateMultiModel

# setting
auto = True
just_one = False
setting_result, setting_model, setting_method = update_settings(just_one, auto, "AstarMulti", 0)

m_path = os.path.join(setting_model["model_dir"], setting_model["model_folder_name"])
m_path = os.path.join(m_path, setting_model["model_base_name"])

nr = 50
setting_result["nr"] = nr

# ---------------------------------------------------------

for i in range(1, 100):
    model_path = m_path + str(i) + ".json"

    # model
    model = CreateMultiModel(setting_model, map_id=setting_result["map_id"], nr=nr, model_path=model_path)

    # AstarMulti
    mrpp_obj = AstarMulti(model, setting_method)

    if mrpp_obj.success:
        print(i, "Success ***************************** ")
    else:
        print()
        print(i, "Failed ----------- ")
        print()
