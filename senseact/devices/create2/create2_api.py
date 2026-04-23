# Copyright (c) 2018, The SenseAct Authors.
# All rights reserved.
#
# This source code is licensed under the BSD-style license found in the
# LICENSE file in the root directory of this source tree.
import serial
import struct
import inspect
import time
import logging
import numpy as np

from multiprocessing import Lock

import senseact.devices.create2.create2_config as create2_config


class Create2SerialInterface(object):
    """The class represents Create2 serial communication interface.

    Allows for easier porting to C in the future if required.
    """
    def __init__(self, port, baudrate, timeout=2.0):
        """Inits Create2SerialInterface object with device-specific parameters.

        Creates and opens a serial connection to the Create2 device. Attempts to wake
        the robot by sending additional pulses on the BRC pin.

        Args:
            port:  a string specifying the port to connect, e.g. '/dev/ttyUSB0'
            baudrate: an integer specifying the target baudrate (should always
                be 115200 on start, unless previously changed by `baud` command)
            timeout: a float specifying the timeout for the read/write block
        """
        self._serial = serial.Serial(port=port,
                                     baudrate=baudrate,
                                     bytesize=serial.EIGHTBITS,
                                     parity=serial.PARITY_NONE,
                                     stopbits=serial.STOPBITS_ONE,
                                     timeout=timeout,
                                     writeTimeout=timeout,
                                     xonxoff=False,
                                     rtscts=False,
                                     dsrdtr=False)
        # Create2 seems to support full-duplex, but we still won't want two threads to do the
        # same operation at the same time (ie. 2 threads both read, or 2 threads both write)
        self._serial_read_lock = Lock()
        self._serial_write_lock = Lock()

        time.sleep(0.1)
        self.pulse()

        self._serial.flush()

    def pulse(self):
        """Pulses the BRC pin to wake or prevent sleep in PASSIVE mode.

        This is the documented way to keep Create2 alive, but it doesn't prevent sleep.
        """
        pass

    def write(self, opcode, data=None):
        """Sends actuation command to the Create2.

        Args:
            opcode: an integer representing a valid opcode
            data: a byte or an array containing the data for each byte of output
        """
        output_bytes = [opcode]
        if isinstance(data, list):
            output_bytes.extend(data)
        elif data is not None:
            output_bytes.append(data)

        logging.debug("Sending opcode {} with data: {}".format(opcode, data))
        with self._serial_write_lock:
            self._serial.write(struct.pack('B' * len(output_bytes), * output_bytes))

    def read(self, num_bytes):
        """Reads sensory data from the Create2.

        Args:
            num_bytes: an integer number of bytes to wait for and read

        Returns:
            A raw byte array containig data received.

        Raises:
            IOError: if nothing is read
        """
        logging.debug("Reading {} bytes from port.".format(num_bytes))
        with self._serial_read_lock:
            data = self._serial.read(num_bytes)

        if len(data) != num_bytes:
            raise IOError("Error reading from serial port. Received: {}".format(data))

        logging.debug("Received: {}".format(data))
        return data

    def read_all(self):
        """Reads from the Create2 until there's nothing in the input buffer.

        Returns:
           A raw byte array containing data received.
        """
        logging.debug("Reading all available data from port.")

        data = b''
        with self._serial_read_lock:
            size = self._serial.in_waiting
            while size:
                data += self._serial.read(size)
                size = self._serial.in_waiting
        logging.debug("Received: {}".format(data))
        return data

    def flush_input(self):
        """Flushes any unread input."""
        with self._serial_read_lock:
            self._serial.reset_input_buffer()

    def flush_output(self):
        """Flushes any unsent output."""
        pass

    def close(self):
        """Closes the serial connection."""
        self._serial.close()


class Create2(object):
    """Main Create2 driver interface."""

    def __init__(self):
        """Creates the api without actually connecting to the device."""
        self._mode = 0

        # create2 needs this amount of time to react to mode change command
        self._internal_time = 0.15

        # store the correct streaming packet ids
        self._stream_packets = []
        self._streaming = False
        self._serial = None

    def connect(self, port, baudrate):
        """Makes the actual connection to Create2.

        Args:
            port: a string specifying the port to use, for example /dev/ttyUSB0
            baudrate: an integer specifying baudrate to connect (Create2 startup in 115200)
        """
        self._serial = Create2SerialInterface(port, baudrate)

    def disconnect(self):
        """Closes the serial connection.

        User should make sure the Create2 is in OFF/PASSIVE mode to avoid
        battery discharging (Create2 can't charge on other mode).
        """
        pass

    # ========== Open Interface commands ==========

    def start(self, *args):
        self._serial.write(create2_config.OPCODE_NAME_TO_CODE['start'])
        time.sleep(self._internal_time)
        self._serial.flush_input()
        self._mode = 1

    def reset(self, *args):
        self._serial.write(create2_config.OPCODE_NAME_TO_CODE['reset'])
        self._serial.flush_input()
        # sleep to give the hardware time to react, log the returned welcome message
        time.sleep(5.0)
        logging.info(self._serial.read_all())

    def stop(self, *args):
        pass

    def baud(self, baudrate, *args):
        pass

    def safe(self, *args):
        pass

    def full(self, *args):
        pass

    def clean(self, *args):
        pass

    def max(self, *args):
        pass

    def spot(self, *args):
        pass

    def seek_dock(self, *args):
        pass

    def power(self, *args):
        pass

    def schedule(self, *args):
        raise NotImplementedError

    def set_day_time(self, *args):
        raise NotImplementedError

    def drive(self, velocity, radius, *args):
        pass

    def drive_direct(self, left, right, *args):
        pass

    def drive_pwm(self, *args):
        raise NotImplementedError

    def motors(self, value, *args):
        pass

    def motors_pwm(self, *args):
        raise NotImplementedError

    def led(self, *args):
        raise NotImplementedError

    def scheduling_led(self, *args):
        raise NotImplementedError

    def digit_led_raw(self, *args):
        raise NotImplementedError

    def buttons(self, *args):
        raise NotImplementedError

    def digit_led_ascii(self, *args):
        raise NotImplementedError

    def song(self, *args):
        raise NotImplementedError

    def play(self, *args):
        raise NotImplementedError

    def sensors(self, packet_id, *args):
        pass

    def query_list(self, *args):
        raise NotImplementedError

    def stream(self, packet_ids, *args):
        # check if all packet ids are valid
        pass

    def pause_resume_stream(self, pause_resume_flag, *args):
        pass

    # ========== Helper methods ==========

    @staticmethod
    def get_op_params(opcode):
        """Returns the parameters definition of a Create2 actuator command.

        Args:
            opcode: an integer representing the opcode of the command

        Returns:
            An OrderedDict containing the parameters.
        """
        pass

    def exec_op(self, opcode, *args):
        """Calls the corresponding command given opcode and arguments.

        Args:
            opcode: an integer representing the opcode of the command
            *args: additional arguments (unprocessed non-raw form) if any
        """
        pass

    @staticmethod
    def get_packet_dtype(packet_id):
        """Gets the numpy datatype of the packet.

        Args:
            packet_id: an integer representing the packet id of the target packet

        Returns:
            A numpy dtype structure.
        """
        pass

    def get_packet(self, packet_id):
        """Gets a single sensor packet information.

        The Create2 guide suggests not calling this faster than 15 ms.

        Args:
            packet_id: an integer representing a valid packet id

        Returns:
            A structured numpy array containing the data received
        """
        pass

    def get_stream_packets(self):
        """Gets the next available stream packets if streaming is enabled.

        Create2 updates the stream every 15 ms, so if the read is less
        frequent than that it could be reading from the buffer and returning
        states that are no longer valid.

        Returns:
            A structured numpy array containing the data received

        Raises:
            IOError:  if after 1 sec still unable to align the packet / pass checksum
        """
        pass

    def verify_mode(self):
        """Helper method to check the Create2's current OI mode against expected.

        Raises:
            Exception when the current mode is not the target.
        """
        pass

    def wake(self):
        """Attempts to ping the Create2 to wake it up.

        Create2 goes to sleep after 5 min in PASSIVE mode.  If docked, the sleep timer is
        60 sec instead.  Pulsing the BRC pin supposed to keep it awake but not in real
        practice.  However, it does seem to useful for waking it.
        """
        pass

