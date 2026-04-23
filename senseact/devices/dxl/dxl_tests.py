#!/usr/bin/env python

import argparse
import time

from math import pi
import matplotlib.pyplot as plt
import numpy as np

import senseact.devices.dxl.dxl_utils as dxl
import senseact.devices.dxl.dxl_mx64 as dxl_mx64


def read_time(driver, port, idn):
    """ Read the entire control table of the DXL MX-64AT device 'N' times and plot the mean & percentile time taken. """
    pass


def random_torque(driver, port, idn):
    """ Read the entire control table and randomly sampled torque commands to the DXL.

    This is done 'N' times and timed. Relevant data is plotted.
    """
    pass


def sync_write_test(driver, port, dxl_ids):
    """ Performs synchronized write operations to a target register in multiple DXLs.

    NOTE: Valid only on select DXL models.

    Args:
        dxl_ids: A list of ints containing DXL id numbers
    """
    pass


def bulk_read_test(driver, port, dxl_ids):
    """ Test bulk read operations.

    Valid only on select DXL models. While not synchronized, it saves time by writing just one
    read command for multiple motors and reads the contiguous block of registers.

    Args:
        dxl_ids: A list of ints containing DXL id numbers. Should only contain 2 ids.
    """
    pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default=None)
    parser.add_argument("--id", default=1, type=int)
    parser.add_argument("--baud", default=1000000, type=int)
    parser.add_argument("--noctypes", default=False, help="Set to use the non ctypes driver",
                        action="store_true")
    args = parser.parse_args()
    # Enable torque and move the actuator for 0.5s
    idn = args.id
    driver = dxl.get_driver(not args.noctypes)
    port = dxl.make_connection(driver, baudrate=args.baud)
    dxl.write_torque_mode_enable(driver, port, idn, 1)
    dxl.write_torque(driver, port, idn, -200)
    time.sleep(5)
    dxl.write_torque(driver, port, idn, 0)
