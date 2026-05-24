#!/usr/bin/env python3
"""
DM-IMU-L1 六轴IMU模块 USB通信驱动
VID: 0x6877 | 设备: /dev/ttyACM0 | 协议: 虚拟串口主动上报

帧格式: 55 AA ID TYPE DATA[float LE] CRC16[2] 0A
  TYPE=01: 加速度 X/Y/Z (3x float)
  TYPE=02: 角速度 X/Y/Z (3x float)
  TYPE=03: 姿态角 Roll/Pitch/Yaw (3x float)
  TYPE=04: 四元数 W/X/Y/Z (4x float)
"""

import struct
import serial
import serial.tools.list_ports
import time
import sys
from dataclasses import dataclass, field
from typing import Optional

# -- 常量 --
VID = 0x6877
FRAME_HEADER = bytes([0x55, 0xAA])
FRAME_TAIL = 0x0A

TYPE_ACCEL = 0x01
TYPE_GYRO = 0x02
TYPE_EULER = 0x03
TYPE_QUAT = 0x04

FRAME_LEN_MAP = {
    TYPE_ACCEL: 19,
    TYPE_GYRO: 19,
    TYPE_EULER: 19,
    TYPE_QUAT: 23,
}

TYPE_NAMES = {
    TYPE_ACCEL: "ACCEL",
    TYPE_GYRO: "GYRO",
    TYPE_EULER: "EULER",
    TYPE_QUAT: "QUAT",
}


# -- 数据结构 --
@dataclass
class IMUData:
    accel: tuple = (0.0, 0.0, 0.0)
    gyro: tuple = (0.0, 0.0, 0.0)
    euler: tuple = (0.0, 0.0, 0.0)
    quat: tuple = (0.0, 0.0, 0.0, 0.0)
    device_id: int = 0
    timestamp: float = 0.0


# -- 帧解析 --
class IMUParser:
    def __init__(self, check_crc: bool = False):
        self.buf = bytearray()
        self.latest = IMUData()
        self.check_crc = check_crc

    def feed(self, data: bytes) -> list:
        self.buf.extend(data)
        results = []

        while True:
            idx = self.buf.find(FRAME_HEADER)
            if idx < 0:
                break
            if idx > 0:
                self.buf = self.buf[idx:]

            if len(self.buf) < 4:
                break

            frame_type = self.buf[3]
            frame_len = FRAME_LEN_MAP.get(frame_type)
            if frame_len is None:
                self.buf = self.buf[2:]
                continue

            if len(self.buf) < frame_len:
                break

            if self.buf[frame_len - 1] != FRAME_TAIL:
                self.buf = self.buf[2:]
                continue

            dev_id = self.buf[2]
            data_bytes = self.buf[4 : frame_len - 3]
            imu_data = self._parse_payload(frame_type, data_bytes)

            if imu_data is not None and self._sane(frame_type, imu_data):
                imu_data.device_id = dev_id
                imu_data.timestamp = time.time()
                self._update_latest(frame_type, imu_data)
                results.append(imu_data)

            self.buf = self.buf[frame_len:]

        return results

    def _parse_payload(self, ftype: int, data: bytes) -> Optional[IMUData]:
        result = IMUData()
        try:
            if ftype == TYPE_ACCEL:
                result.accel = struct.unpack("<fff", data)
            elif ftype == TYPE_GYRO:
                result.gyro = struct.unpack("<fff", data)
            elif ftype == TYPE_EULER:
                result.euler = struct.unpack("<fff", data)
            elif ftype == TYPE_QUAT:
                result.quat = struct.unpack("<ffff", data)
            else:
                return None
        except struct.error:
            return None
        return result

    def _sane(self, ftype: int, d: IMUData) -> bool:
        """过滤明显错误的数据 (加速度/角速度 < 500, 四元数分量 <= 1)"""
        def ok3(vals):
            return all(abs(v) < 500.0 for v in vals)
        if ftype == TYPE_ACCEL:
            return ok3(d.accel)
        elif ftype == TYPE_GYRO:
            return ok3(d.gyro)
        elif ftype == TYPE_EULER:
            return ok3(d.euler)
        elif ftype == TYPE_QUAT:
            return all(abs(v) <= 1.01 for v in d.quat)
        return False

    def _update_latest(self, ftype: int, data: IMUData):
        if ftype == TYPE_ACCEL:
            self.latest.accel = data.accel
        elif ftype == TYPE_GYRO:
            self.latest.gyro = data.gyro
        elif ftype == TYPE_EULER:
            self.latest.euler = data.euler
        elif ftype == TYPE_QUAT:
            self.latest.quat = data.quat
        self.latest.device_id = data.device_id
        self.latest.timestamp = data.timestamp


# -- 指令构造 --
def build_cmd(payload: bytes) -> bytes:
    """快捷指令: AA + payload + 0D"""
    return bytes([0xAA]) + payload + bytes([0x0D])


def cmd_restart() -> bytes:
    return build_cmd(bytes([0x00, 0x00]))

def cmd_setup_mode(enter: bool = True) -> bytes:
    return build_cmd(bytes([0x06, 0x01 if enter else 0x00]))

def cmd_normal_mode() -> bytes:
    return build_cmd(bytes([0x06, 0x00]))

def cmd_save_params() -> bytes:
    return build_cmd(bytes([0x03, 0x01]))

def cmd_enable_output(accel=True, gyro=True, euler=True, quat=True) -> list:
    cmds = []
    cmds.append(build_cmd(bytes([0x01, 0x14 if accel else 0x04])))
    cmds.append(build_cmd(bytes([0x01, 0x15 if gyro else 0x05])))
    cmds.append(build_cmd(bytes([0x01, 0x16 if euler else 0x06])))
    cmds.append(build_cmd(bytes([0x01, 0x17 if quat else 0x07])))
    return cmds

def cmd_set_feedback_interval(interval_ms: int) -> bytes:
    return build_cmd(bytes([0x02]) + struct.pack("<H", interval_ms))

def cmd_set_can_id(can_id: int) -> bytes:
    return build_cmd(bytes([0x08, can_id & 0xFF]))

def cmd_set_output_interface(interface: int) -> bytes:
    """00:USB 01:485 02:CAN 03:VOFA"""
    return build_cmd(bytes([0x0A, interface & 0xFF]))

def cmd_reset_angle() -> bytes:
    return build_cmd(bytes([0x0C, 0x01]))

def cmd_gyro_calibration() -> bytes:
    return build_cmd(bytes([0x03, 0x02]))

def cmd_accel_calibration() -> bytes:
    return build_cmd(bytes([0x03, 0x03]))

def cmd_factory_reset() -> bytes:
    return build_cmd(bytes([0x0B, 0x01]))


# -- 设备管理 --
def find_imu_port() -> Optional[str]:
    for port in serial.tools.list_ports.comports():
        if port.vid == VID:
            return port.device
    return None

def list_ports_info():
    for port in serial.tools.list_ports.comports():
        vid = f"0x{port.vid:04X}" if port.vid else "N/A"
        pid = f"0x{port.pid:04X}" if port.pid else "N/A"
        print(f"  {port.device}: VID={vid} PID={pid} {port.description}")


class DMIMU:
    """DM-IMU-L1 USB 通信"""

    def __init__(self, port: str = None, baudrate: int = 115200):
        if port is None:
            port = find_imu_port()
            if port is None:
                raise RuntimeError(
                    f"未找到 VID=0x{VID:04X} 的设备，检查 USB 连接"
                )
        self.port = port
        self.baudrate = baudrate
        self.ser: Optional[serial.Serial] = None
        self.parser = IMUParser()
        self._reconnect_count = 0

    def open(self):
        self.ser = serial.Serial(self.port, self.baudrate, timeout=0.5)
        print(f"[DM-IMU] 已连接 {self.port}")

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
        print("[DM-IMU] 已断开")

    def send_cmd(self, cmd: bytes):
        if self.ser and self.ser.is_open:
            self.ser.write(cmd)
            self.ser.flush()

    def read_data(self) -> list:
        if not self.ser or not self.ser.is_open:
            self._try_reconnect()
            return []
        try:
            n = self.ser.in_waiting
            if n > 0:
                raw = self.ser.read(n)
                if raw:
                    return self.parser.feed(raw)
            return []
        except (serial.SerialException, OSError) as e:
            self._reconnect_count += 1
            if self._reconnect_count <= 3 or self._reconnect_count % 100 == 0:
                print(f"[DM-IMU] 串口异常 (第{self._reconnect_count}次): {e}")
            self._try_reconnect()
            return []

    def _try_reconnect(self):
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        retry = 0
        while retry < 500:
            try:
                self.ser = serial.Serial(self.port, self.baudrate, timeout=0.01)
                self.ser.reset_input_buffer()
                if self._reconnect_count % 50 == 1:
                    print(f"[DM-IMU] 重连成功 {self.port} (累计{self._reconnect_count}次)")
                return
            except (serial.SerialException, OSError):
                retry += 1
                time.sleep(0.05)
        print(f"[DM-IMU] 重连失败, 已重试 {retry} 次")

    @property
    def latest(self) -> IMUData:
        return self.parser.latest

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *args):
        self.close()


# -- 命令行 --
def main():
    print("DM-IMU-L1 USB 读取工具")
    print("=" * 50)

    port = find_imu_port()
    if port is None:
        print(f"未找到 VID=0x{VID:04X} 的设备")
        print("当前可用串口:")
        list_ports_info()
        sys.exit(1)

    print(f"找到设备: {port}")

    with DMIMU(port) as imu:
        print("开始读取数据 (Ctrl+C 退出)...\n")
        header = f"{'时间':>10s} | {'加速度 X/Y/Z':>30s} | {'角速度 X/Y/Z':>30s} | {'姿态 Roll/Pitch/Yaw':>30s} | 四元数 W/X/Y/Z"
        print(header)
        print("-" * len(header))

        try:
            while True:
                imu.read_data()  # 喂数据到 parser
                d = imu.latest
                ax, ay, az = d.accel
                gx, gy, gz = d.gyro
                rx, ry, rz = d.euler
                qw, qx, qy, qz = d.quat

                t = time.strftime("%H:%M:%S", time.localtime(d.timestamp))
                print(f"\r{t} | {ax:+8.3f} {ay:+8.3f} {az:+8.3f} | "
                      f"{gx:+8.3f} {gy:+8.3f} {gz:+8.3f} | "
                      f"{rx:+8.2f} {ry:+8.2f} {rz:+8.2f} | "
                      f"Q:{qw:+.3f} {qx:+.3f} {qy:+.3f} {qz:+.3f}",
                      end="", flush=True)
                time.sleep(0.01)
        except KeyboardInterrupt:
            print("\n\n已退出")


if __name__ == "__main__":
    main()
