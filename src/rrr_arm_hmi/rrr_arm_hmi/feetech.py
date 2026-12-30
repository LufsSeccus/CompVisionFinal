"""Feetech STS bus (the SO-101's STS3215 servos), protocol 0, over a USB serial adapter. No ROS.

Packets: FF FF id len instr params checksum, checksum = ~(id + len + instr + params). 1 Mbaud.
Only what the SO-101 driver needs: ping, read, write, sync write of goal positions.
"""
from __future__ import annotations

import glob
import time

import serial

PING, READ, WRITE, SYNC_WRITE = 0x01, 0x02, 0x03, 0x83
BROADCAST = 0xFE
# register addresses (STS3215)
TORQUE_ENABLE, ACCELERATION, GOAL_POSITION = 40, 41, 42
P_GAIN, D_GAIN, I_GAIN = 21, 22, 23
PRESENT_POSITION, PRESENT_LOAD, PRESENT_VOLTAGE, PRESENT_TEMPERATURE = 56, 60, 62, 63


class BusError(IOError):
    pass


class Bus:
    def __init__(self, port: str, baud: int = 1_000_000, timeout: float = 0.02):
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, baud, timeout
        self.s.dtr = self.s.rts = False                    # no reset pulses on boards that wire them
        self.s.open()

    def close(self):
        self.s.close()

    @staticmethod
    def _packet(body: list) -> bytes:
        return bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])

    def _reply(self, n_params: int) -> bytes:
        r = self.s.read(6 + n_params)
        if len(r) < 6 + n_params or r[0] != 0xFF or r[1] != 0xFF:
            raise BusError(f"no reply ({len(r)} bytes)")
        if (~sum(r[2:-1])) & 0xFF != r[-1]:
            raise BusError("bad checksum")
        return r[5:5 + n_params]

    def ping(self, i: int) -> bool:
        self.s.reset_input_buffer()
        self.s.write(self._packet([i, 2, PING]))
        try:
            self._reply(0)
            return True
        except BusError:
            return False

    def read(self, i: int, addr: int, n: int, tries: int = 2) -> int:
        """One retry: a single lost reply (noise, a busy servo) is common and harmless."""
        for k in range(tries):
            self.s.reset_input_buffer()
            self.s.write(self._packet([i, 4, READ, addr, n]))
            try:
                d = self._reply(n)
                return d[0] if n == 1 else d[0] | (d[1] << 8)
            except BusError:
                if k == tries - 1:
                    raise

    def write(self, i: int, addr: int, value: int, n: int):
        data = [value & 0xFF] if n == 1 else [value & 0xFF, (value >> 8) & 0xFF]
        self.s.reset_input_buffer()
        self.s.write(self._packet([i, 3 + n, WRITE, addr] + data))
        self._reply(0)

    def sync_goal(self, goals: dict):
        """Goal positions {id: raw} in one packet (no replies)."""
        params = [GOAL_POSITION, 2]
        for i, v in goals.items():
            params += [i, v & 0xFF, (v >> 8) & 0xFF]
        self.s.write(self._packet([BROADCAST, len(params) + 2, SYNC_WRITE] + params))
        time.sleep(0.0005)

    def load_pct(self, i: int) -> float:
        v = self.read(i, PRESENT_LOAD, 2)
        return (v & 0x3FF) / 10.0 * (-1 if v & 0x400 else 1)


def find_port(motor_id: int = 1) -> str | None:
    """The USB serial port where servo `motor_id` answers (the name changes when it is replugged)."""
    for port in sorted(glob.glob("/dev/serial/by-id/*")) + sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*")):
        try:
            bus = Bus(port)
        except (OSError, serial.SerialException):
            continue
        try:
            if bus.ping(motor_id):
                return port
        finally:
            bus.close()
    return None
