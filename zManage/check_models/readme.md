# A* for Multi-Robot Path Planning

## Note

### setting_method

- Basic - optimal - very slow ***
setting_method = {"op_method": "fr", "increase_cost": False, "after_reached": True, "k2": -1, "rc_coeff":1.0, "max_time": 60}
- Basic Fast - suboptimal - very fast
setting_method = {"op_method": "fr", "increase_cost": True, "after_reached": False, "k2": -1, "do_caop": False, "do_cag": False, "rc_coeff":1.0, "max_time": 60}  

### op_method

fc, fr, fpc, fhc, fpr, fhr

## to do

sth
