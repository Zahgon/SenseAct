# Copyright (c) 2018, The SenseAct Authors.
# All rights reserved.
#
# This source code is licensed under the BSD-style license found in the
# LICENSE file in the root directory of this source tree.
import time
import logging
import os
import signal

from threading import Thread
from multiprocessing import Process

from senseact.sharedbuffer import SharedBuffer


class Communicator(Process):
    """An abstract base class for device-specific packet communicators.

    Communicators create interface between a physical device and
    a Reinforcement Learning system. A communciator facilitates reading
    sensory data from the device and sending actuation data to the device
    if applicable. A communicator runs two python threads,
    one of them "listens" to device and transfer sensory data as soon
    as those are available, the other waits on actuation commands from RL
    system and transfers those to the device as soon as those are available.
    The threads are run asynchronous in order to avoid blocking and unnecessary
    delays. Typically, one would create one instance of Communicator
    per device, which will handle the packet communication with that device,
    for example, a Dynamixel actuator or a camera. A Communicator object
    can be instantiated by inheriting this class and implementing _sensor_handler
    for listening to a device and implementing _actor_handler to transfer
    actuation commands. The two python threads run these two methods continually.
    There can be communicators having only one of the methods implemented and
    thus running only one of the threads for a device with simplex communication.

    Attrbiutes:
        use_sensor: a boolean specifying whether given communicator
            transmits sensory data.
        use_actuator: a boolean specifying whether given communicator
            transmits actuation data
        sensor_buffer: a SharedBuffer object containing the latest sensory
            data to be received from a device and stored in the buffer by
            _sensor_handler
        actuator_buffer: a SharedBuffer object containing the latest
            actuation data based on agent's action, which is to be received
            from the buffer by _actuator_handler
    """

    def __init__(self, sensor_args, actuator_args, use_sensor=True, use_actuator=True):
        """Inits communicator class with device-specific sensor and actuation arguments.

        Args:
            sensor_args: a dictionary containing information about device-specific
                sensory data in the format:
                {
                'buffer_len': length of the sensor buffer, where each element is an array
                'array_len': size of the array required to store a single sensory packet
                'array_type': ctypes shared array data type, e.g. 'd'
                'np_array_type': numpy array data type, e.g. 'float64', a shared array
                                type is interpreted to
                }
            actuator_args: a dictionary containing information about device-specific
                actuation commands in the format specified above.
            use_sensor: a boolean, indicating whether communicator will transfer
                sensory data
            use_actuator: a boolean, indicating whether communicator will transfer
                actuation data (e.g. video cameras may not have actuations)
        """
        super(Communicator, self).__init__()
        self.use_sensor = use_sensor
        self.use_actuator = use_actuator
        self._parent_pid = os.getpid()
        self._sensor_thread = None
        self._actuator_thread = None
        self._sensor_running = False
        self._actuator_running = False
        if self.use_sensor:
            self.sensor_buffer = SharedBuffer(**sensor_args)

        if self.use_actuator:
            self.actuator_buffer = SharedBuffer(**actuator_args)

    def run(self):
        """Starts sensor and actuator related threads/processes if they exist."""
        pass

    def _sensor_start(self):
        """Starts sensor thread."""
        pass

    def _actuator_start(self):
        """Starts actuator thread."""
        pass

    def _sensor_run(self):
        """Loop for handling sensors."""
        pass

    def _actuator_run(self):
        """Loop for handling actuators."""
        pass

    def _sensor_handler(self):
        """Handles sensor packet communication and necessary processing.

        Re-establishes connection when it is lost.
        """
        raise NotImplementedError

    def _actuator_handler(self):
        """Handles actuator packet communication and necessary processing.

        Re-establishes connection when it is lost.
        """
        raise NotImplementedError

    def _close(self, *args, **kwargs):
        """Closes child threads and processes and performs necessary clean up.

        Close method can only be called on the spawn-process after `run` is called.
        *args, **kwargs - arguments required by signal.SIGTERM
        """
        pass

