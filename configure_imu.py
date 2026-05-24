#!/usr/bin/env python3
"""DM-IMU-L1 初始化和配置工具

使用方法:
  python3 configure_imu.py              # 自动查找设备并配置
  python3 configure_imu.py --reset      # 恢复出厂设置
  python3 configure_imu.py --zero       # 角度置零
"""

import sys
import time
from dm_imu import (
    DMIMU, find_imu_port, list_ports_info,
    cmd_setup_mode, cmd_normal_mode, cmd_save_params,
    cmd_enable_output, cmd_set_feedback_interval,
    cmd_reset_angle, cmd_factory_reset,
    cmd_gyro_calibration, cmd_accel_calibration,
)


def configure(port: str, accel=True, gyro=True, euler=True, quat=True, interval_ms=10):
    """典型初始化: 进入设置模式 -> 配置数据输出 -> 设置频率 -> 保存 -> 正常模式"""
    with DMIMU(port) as imu:
        print("1. 进入设置模式...")
        imu.send_cmd(cmd_setup_mode(enter=True))
        time.sleep(0.1)

        print(f"2. 配置数据输出 (ACCEL={accel} GYRO={gyro} EULER={euler} QUAT={quat})...")
        for cmd in cmd_enable_output(accel=accel, gyro=gyro, euler=euler, quat=quat):
            imu.send_cmd(cmd)
            time.sleep(0.02)

        print(f"3. 设置反馈间隔 {interval_ms}ms ({1000//interval_ms}Hz)...")
        imu.send_cmd(cmd_set_feedback_interval(interval_ms))
        time.sleep(0.1)

        print("4. 保存参数...")
        imu.send_cmd(cmd_save_params())
        time.sleep(0.1)

        print("5. 返回正常模式...")
        imu.send_cmd(cmd_normal_mode())

        print("配置完成!")


def reset_angle(port: str):
    """角度置零"""
    with DMIMU(port) as imu:
        imu.send_cmd(cmd_setup_mode(enter=True))
        time.sleep(0.1)
        imu.send_cmd(cmd_reset_angle())
        time.sleep(0.1)
        imu.send_cmd(cmd_save_params())
        time.sleep(0.1)
        imu.send_cmd(cmd_normal_mode())
        print("角度已置零!")


def factory_reset(port: str):
    """恢复出厂设置"""
    with DMIMU(port) as imu:
        imu.send_cmd(cmd_factory_reset())
        print("恢复出厂设置完成 (设备将重启)")


def main():
    port = find_imu_port()
    if port is None:
        print("未找到 DM-IMU-L1 设备。当前串口列表:")
        list_ports_info()
        sys.exit(1)

    print(f"找到设备: {port}")

    if "--reset" in sys.argv:
        factory_reset(port)
    elif "--zero" in sys.argv:
        reset_angle(port)
    elif "--cal-gyro" in sys.argv:
        with DMIMU(port) as imu:
            imu.send_cmd(cmd_setup_mode(True))
            time.sleep(0.1)
            imu.send_cmd(cmd_gyro_calibration())
            time.sleep(0.1)
            imu.send_cmd(cmd_save_params())
            time.sleep(0.1)
            imu.send_cmd(cmd_normal_mode())
            print("陀螺静态校准已启动")
    elif "--cal-accel" in sys.argv:
        with DMIMU(port) as imu:
            imu.send_cmd(cmd_setup_mode(True))
            time.sleep(0.1)
            imu.send_cmd(cmd_accel_calibration())
            time.sleep(0.1)
            imu.send_cmd(cmd_save_params())
            time.sleep(0.1)
            imu.send_cmd(cmd_normal_mode())
            print("加计六面校准已启动")
    else:
        configure(port)


if __name__ == "__main__":
    main()
