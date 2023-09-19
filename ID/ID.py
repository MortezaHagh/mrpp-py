

class Groups:
    def __init__(self, model, setting_mrpp):
        
        # statistics
        self.n_closed = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_expanded_1 = 0
        self.n_expanded_2 = 0
        self.n_final_open = 0
        self.n_unique = 0

        # setting
        self.do_plot = False  # True False
        self.rc_coeff = setting_mrpp["rc_coeff"]
        self.op_method = setting_mrpp["op_method"]
        self.after_reached = setting_mrpp["after_reached"]
        self.k2 = setting_mrpp["k2"]