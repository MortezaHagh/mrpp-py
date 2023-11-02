import os

folder = "/home/piotr/dev/MRPP/MRPP-Py/zManage/Models/Models_32x32_obst20_1/"

count = 1

for file in os.listdir(folder):
    oldName = os.path.join(folder, file)

    s = file.split("model_32x32_i")
    if len(s)>1:
        # if int(s[1][0]) > 5:
            # s2 = str(count) + ".json"
        s2 = str(count) + ".json"
        s2 = "model_32x32_i" + s2

        newName = os.path.join(folder, s2)
        os.rename(oldName, newName)
        count = count + 1
