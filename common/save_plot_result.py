import os
import sys
import pickle
import matplotlib.pyplot as plt
from common.plottingM import Plotter

# script_directory = os.path.dirname(os.path.abspath(sys.argv[0]))
# sys.path.append(os.path.join(script_directory, '..'))


def save_plot_result(model, eval_obj, setting_result, setting_method):
    result_path = setting_result["save_path"]
    nr = setting_result["nr"]
    map_id = str(setting_result["map_id"])
    mrpp = setting_result["mrpp"]
    op_method = setting_method["op_method"]
    name = "sim-" + mrpp + "-" + op_method + "-" + map_id + "-" + str(nr) + "-"

    # save data pkl
    if setting_result["do_save"]:
        named = name+'.pkl'
        save_dir = os.path.join(result_path, 'Data/'+named)
        with open(save_dir, 'wb') as f:
            pickle.dump(eval_obj, f, pickle.HIGHEST_PROTOCOL)

    # plot
    plot_dyno = setting_result["plot_dyno"]
    save_dir = os.path.join(result_path, 'Figs/' + name)
    if setting_result["do_plot"]:
        if not setting_result["plot_anim"]:
            # plot
            plotter = Plotter(model, plot_dyno)
            plotter.plot_solution(eval_obj.paths)
            if setting_result["do_save"]:
                plt.savefig(save_dir+".png")
                plt.savefig(save_dir+"svg", format="svg",dpi=300)
            plt.show()
        else:
            # animation
            plot_dyno = False  # False True
            plotter = Plotter(model, plot_dyno)
            plotter.plot_anim(eval_obj.paths)
            if setting_result["do_save"]:
                plotter.anim.save(save_dir+'.gif', fps=2)
            plt.show()

    # results
    do_print = setting_result["do_print"]
    if do_print:
        print(" ")
        print(" ------------------ " + mrpp + " ------------------ ")
        print("max_steps:", eval_obj.max_steps)
        print('total_steps:', eval_obj.total_steps)
        print('time:', eval_obj.proc_time)
        print('total_length:', eval_obj.total_length)
        print('total_turns:', eval_obj.total_turns)
        print('total_smoothness:', eval_obj.total_smoothness)
        print(" ------------- statistics ------------------ ")
        print("n_expanded_1:", eval_obj.n_expanded_1)
        print("n_expanded_2:", eval_obj.n_expanded_2)
        print("n_opened:", eval_obj.n_opened)
        print("n_reopened:", eval_obj.n_reopened)
        print("n_final_open:", eval_obj.n_final_open)
        print("  ")
