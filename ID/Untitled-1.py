
temp_r_groups = [[3, 10], [8,0,7,11]]
all_collided_robots = []
collison_group_ids = []
r_groups = []
prev_r_groups = [[9, 3, 6], [8, 4, 7]]

for trg in temp_r_groups:
    all_collided_robots.extend(trg[:])
    flag1 = False
    for rr in trg:
        for iprg, prg in enumerate(prev_r_groups):
            if rr in prg:
                collison_group_ids.append(iprg)
                if not flag1:
                    r_groups.append(list(set(trg).union(set(prg))))
                flag1 = True
                # break
        # if flag1:
        #     break

print( " r_groups" , r_groups)
print( " collison_group_ids" , collison_group_ids)

