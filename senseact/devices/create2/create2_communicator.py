# Copyright (c) 2018, The SenseAct Authors.
# All rights reserved.
#
# This source code is licensed under the BSD-style license found in the
# LICENSE file in the root directory of this source tree.
import time
import logging
import numpy as np

from senseact.devices.create2.create2_api import Create2
from senseact.communicator import Communicator
from senseact.sharedbuffer import SharedBuffer


class Create2Communicator(Communicator):
    """The class implements communicator for Create2 device."""
    def __init__(self, sensor_packet_ids, opcodes, port='/dev/ttyUSB0', baudrate=115200,
                 buffer_len=SharedBuffer.DEFAULT_BUFFER_LEN):
        """Inits the communicator object with device-specific parameters.

        Args:
            sensor_packet_ids: a list of integer packet ids we are interested in
            opcodes: a list of integer opcodes of the action we will be taking
            port: a string specifying the port of the serial connection
            baudrate: an integer specifying the baudrate to connect at
        """
        self._create2 = Create2()
        self._sensor_packet_ids = sensor_packet_ids
        self._port = port
        self._baudrate = baudrate

        # gather info for total sensor packets size
        sensor_packet_dtypes = []
        for packet_id in sensor_packet_ids:
            sensor_packet_dtypes.extend(self._create2.get_packet_dtype(packet_id).descr)
        final_sensor_dtype = np.dtype(sensor_packet_dtypes)

        sensor_args = {'buffer_len': buffer_len,
                       'array_len': final_sensor_dtype.itemsize,
                       'array_type': 'b',
                       'np_array_type': final_sensor_dtype,
                       }

        # gather info for max actuator command parameters size
        # TODO support the song command with variable parameter list when implemented
        max_params = 0
        for opcode in opcodes:
            max_params = max(max_params, len(self._create2.get_op_params(opcode)))

        actuator_args = {'buffer_len': buffer_len,
                         'array_len': 1 + max_params,     # add one for opcode itself
                         'array_type': 'i',
                         'np_array_type': 'i',
                         }

        super(Create2Communicator, self).__init__(use_sensor=True, use_actuator=True,
                                                  sensor_args=sensor_args, actuator_args=actuator_args)

    def run(self):
        """Method called by Python when the communicator process is started."""
        pass

    def _sensor_handler(self):
        """Implement the main sensor handler for the communicator.

        Read as fast as possible, let the checksum check catch any corrupted data.  Or
        we could limit to 15 ms, which is how often Create2 update its state.
        """
        pass

    def _actuator_handler(self):
        """Implements the main actuator handler for the communicator."""
        pass

    def _connect(self):
        """Helper method to connect to the Create2.

        Includes all the operations needed to start the Create2 up properly for RL.
        """
        pass

    def _disconnect(self):
        """Helper method to disconnect from the Create2.

        Includes all the operations to fully close the Create2.
        """
        pass

    def _reconnect(self):
        """Helper method for reconnect to the Create2.

        Called when there is trouble with the connection (such as sleeping at the dock).
        Note that if the Create2 was not in PASSIVE mode before, its mode will be
        switched back to PASSIVE.
        """
        pass
