"""Read the numeric rows of an ArmLab configuration file."""

import sys
import numpy as np


def parse_dh_param_file(dh_config_file):
    assert dh_config_file is not None
    f_line_contents = None
    with open(dh_config_file, "r") as f:
        f_line_contents = f.readlines()

    assert f.closed
    assert f_line_contents is not None
    # Skip the header and keep columns in file order.
    dh_params = np.asarray([line.rstrip().split(",") for line in f_line_contents[1:]])
    dh_params = dh_params.astype(float)
    return dh_params


# The PoX configuration reader is a placeholder.
def parse_pox_param_file(dh_config_file):
    pass
