# Copyright (c) 2018, The SenseAct Authors.
# All rights reserved.
#
# This source code is licensed under the BSD-style license found in the
# LICENSE file in the root directory of this source tree.
import socket
import time
import numpy as np
from senseact.communicator import Communicator
from senseact.devices.ur import ur_utils
from senseact.sharedbuffer import SharedBuffer
from threading import Lock


class URCommunicator(Communicator):
    """Communicator class for UR5 robot with artificial packet delays.

    This class implements UR-robot specific paket communicator.
    The packets it receives from UR-robot is of type
    `ur_utils.REALTIME_COMM_PACKET`. The actuator commands it allows
    sending currently are:
    - servoj
    - speedj
    - movej
    - movel
    - stopj
    - unlock protective stop.
    The code allows for introducing artificial sensory packet delays
    to study the effect of delays on learning algorithms.
   """

    def __init__(self, host,
                 delay=0,
                 actuation_sync_period=True,
                 disable_nagle_algorithm=True,
                 speedj_timeout=0.5,
                 buffer_len=None
                 ):
        """Inits URCommunicator class with device- and task-specific parameters.

        Args:
            host: a string specifying UR5 Controller IP address
            actuation_sync_period: a boolean specifying whther to sync sending
                actuations to UR5 with receiving sensory packets from UR5
            delay: a float specifying artificial sensory packet delay in s
            disable_nagle_algorithm: a boolean specifying a parameter in
                socket class
            speedj_timeout: a float specifying time-out on a speedj command in s
            buffer_len: an integer length of sensor and actuation buffers
        """
        self._host = host
        self._delay = delay
        self._disable_nagle_algorithm = disable_nagle_algorithm
        self._actuation_sync_period = actuation_sync_period
        self._speedj_timeout = speedj_timeout

        # The number of sensor reads since the last actuator write
        self._num_reads = 0
        self._num_read_lock = Lock()

        self._buffer_len = buffer_len
        if buffer_len is None:
            self._buffer_len = SharedBuffer.DEFAULT_BUFFER_LEN

        sensor_args = {'buffer_len': self._buffer_len,
                       'array_len': ur_utils.REALTIME_COMM_PACKET_SIZE,
                       'array_type': 'b',
                       'np_array_type': ur_utils.REALTIME_COMM_PACKET,
                       }

        actuator_args = {'buffer_len': self._buffer_len,
                         'array_len': 1 + max([x['size'] for x in ur_utils.COMMANDS.values()]),
                         'array_type': 'd',
                         'np_array_type': 'd',
                         }

        super(URCommunicator, self).__init__(use_sensor=True,
                                             use_actuator=True,
                                             sensor_args=sensor_args,
                                             actuator_args=actuator_args)

        # make connections
        self._sock = URCommunicator.make_connection(
            self._host,
            port=ur_utils.REALTIME_COMM_CLIENT_INTERFACE_PORT,
            disable_nagle_algorithm=self._disable_nagle_algorithm
        )
        self._sock.settimeout(0.2)

        self._dashboard_sock = URCommunicator.make_connection(
            host=self._host,
            port=ur_utils.DASHBOARD_SERVER_PORT,
            disable_nagle_algorithm=self._disable_nagle_algorithm
        )
        time.sleep(0.5)

        self._start_time = time.time()
        self._previous_start_time = time.time()
        self._recv_time = self._start_time
        self._prev_recv_time = self._start_time

        self._last_command = None
        self._commands_queue = []
        self._sent_times = []


        # This flag is specific to the `actuator_handle`, used to stop it from sending
        # actuation command in the event of a lost connection, which is detected and
        # re-established from `_sensor_handler`. This is the only way the sensor and
        # the actuator threads communicate.
        self._stop = False

    def _sensor_handler(self):
        """Receives and stores sensory packets from UR5.

        Waits for packets to arrive from UR-robot through `socket.recv` call,
        checks for any delay in transmission, and stores the packet in `sensor_buffer`.
        This method also handles re-establishing of a lost connection.

        Raises: IOError, ValueError - data convertion errors.

        """
        pass

    def _actuator_handler(self):
        """Sends actuation commands to UR5.

        Waits for `actuator_buffer` being updated. If the connection
        is lost, does not do anything. Otherwise, proceeds with
        sending the command corresponding to the content of
        `actuator_buffer` with an added delay. The delay is randomly
        exponentially distributed with scale set by self._delay attribute."""
        pass

    def pre_check(self, data):
        """Checks time and completeness of packet reception.

        Args:
            data: a numpy array with sensory information received from UR5
        """
        pass

    @staticmethod
    def make_connection(host, port, disable_nagle_algorithm):
        """Establishes a TCP/IP socket connection with a UR5 controller.

        Args:
            host: a string specifying UR5 Controller IP address
            port: a string specifying UR5 Controller port
            disable_nagle_algorithm: a boolean specifying whether to
                disable nagle algorithm

        Returns:
             None or TCP socket connected to UR5 device.
        """
        sock = None
        for res in socket.getaddrinfo(host,
                                      port,
                                      socket.AF_UNSPEC,
                                      socket.SOCK_STREAM):
            afam, socktype, proto, canonname, sock_addr = res
            del canonname
            try:
                sock = socket.socket(afam, socktype, proto)
                if disable_nagle_algorithm:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, True)
            except OSError as msg:
                print(msg)
                sock = None
                continue
            try:
                sock.connect(sock_addr)
            except OSError as msg:
                print(msg)
                sock.close()
                sock = None
                continue
            break
        return sock
