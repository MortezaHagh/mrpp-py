# M*

## Versions

- mstar_h2_all_: complete, setting (reopen cost_increase): increase_cost(True), after_reached(False)
- mstar_h3_all_: complete, setting (simple): increase_cost(False), after_reached(True)

- mstar_h4_1: dev: eval_opt_paths (len(self.top_nodej.col_set) all)
- mstar_h4_2: dev: eval_opt_paths (len(self.top_nodej.col_set) > 0)
- mstar_h4_3: dev: eval_opt_paths + eval_coll_at_goal

- **todo** mstar_h4: displacement of robot at goal when collision 


## A*

- astar: normal
- astar_2: find g for all nodes
- astar_3: return all best neighbors


## note

- coll set seperate : i,j k,m ... for mstar_h4_3
- coll at goal: displace the robot at goal
