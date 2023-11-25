# M*

## Versions

- mstar_h3_all_: complete, setting (simple): increase_cost(False), after_reached(True)

## A*

- astar: normal
- astar_2: find g for all nodes


## note

- coll set seperate : i,j k,m ... for mstar_h4_3
- coll at goal: displace the robot at goal



setting_method = {"op_method": "fr", "increase_cost": False, "after_reached": True, "k2": -1, "do_caop": False, "do_cag": False, "rc_coeff":1.0, "max_time": 60}  # Basic - optimal - very slow ***
# setting_method = {"op_method": "fr", "increase_cost": True, "after_reached": False, "k2": -1, "do_caop": False, "do_cag": False, "rc_coeff":1.0, "max_time": 60} # Basic Fast - suboptimal - very fast
# setting_method = {"op_method": "fr", "increase_cost": False, "after_reached": True, "k2": -1, "do_caop": True, "do_cag": False, "rc_coeff":1.0, "max_time": 60} # Dev - optimal - slow
# setting_method = {"op_method": "fhr", "increase_cost": False, "after_reached": True, "k2": -1, "do_caop": True, "do_cag": True, "rc_coeff":1.0, "max_time": 60} # Dev - suboptimal - fast
# fc, fr, fpc, fhc, fpr, fhr
# do_caop: check all optimal paths
# do_cag: check collision at goal