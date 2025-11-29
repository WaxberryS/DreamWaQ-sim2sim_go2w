import usb.core
import usb.util
import serial
import serial.tools.list_ports
import numpy as np

from hardware.DM_CAN import *

def get_all_ports(pid, vid):
    """获取所有匹配指定VID和PID的串口号"""
    ports = []
    for port in serial.tools.list_ports.comports():
        if port.vid == vid and port.pid == pid:
            ports.append(port.device)
    return ports


def find_port_by_pid(pid, vid=None):
    """
    根据PID（和可选的VID）查找对应的串口号

    参数:
    - pid: 产品ID（如0x5678）
    - vid: 厂商ID（如0x1234），可选

    返回:
    - 若找到，返回串口号（如COM3或/dev/ttyUSB0）；否则返回None
    """
    # 获取所有串口设备
    ports = list(serial.tools.list_ports.comports())

    for port in ports:
        try:
            # 检查端口是否有VID和PID信息
            if port.pid is None:
                continue

            # 匹配PID（和可选的VID）
            if port.pid == pid:
                if vid is None or port.vid == vid:
                    return port.device
        except (AttributeError, ValueError) as e:
            continue

    return None

def port_searcher(com_port):
    # position = int(-1)
    """
        position定义：0代表RL串口，
                     1代表RR串口
                     2代表WA串口
                     3代表FL串口
                     4代表FR串口
    """

    rl_h = Motor(DM_Motor_Type.DM4310, 0x08, 0x18)
    rl_t = Motor(DM_Motor_Type.DM4310, 0x09, 0x19)
    rl_c = Motor(DM_Motor_Type.DM4310, 0x0A, 0x1A)
    rr_h = Motor(DM_Motor_Type.DM4310, 0x0B, 0x1B)
    rr_t = Motor(DM_Motor_Type.DM4310, 0x0C, 0x1C)
    rr_c = Motor(DM_Motor_Type.DM4310, 0x0D, 0x1D)

    wa_m = Motor(DM_Motor_Type.DM4340, 0x01, 0x11)

    fl_h = Motor(DM_Motor_Type.DM4310, 0x02, 0x12)
    fl_t = Motor(DM_Motor_Type.DM4310, 0x03, 0x13)
    fl_c = Motor(DM_Motor_Type.DM4310, 0x04, 0x14)
    fr_h = Motor(DM_Motor_Type.DM4310, 0x05, 0x15)
    fr_t = Motor(DM_Motor_Type.DM4310, 0x06, 0x16)
    fr_c = Motor(DM_Motor_Type.DM4310, 0x07, 0x17)
    test_device = serial.Serial(com_port, 921600, timeout=2.0)
    test_can = MotorControl(test_device)

    test_can.addMotor(rl_h)
    test_can.addMotor(rl_t)
    test_can.addMotor(rl_c)
    test_can.addMotor(rr_h)
    test_can.addMotor(rr_t)
    test_can.addMotor(rr_c)
    test_can.addMotor(wa_m)
    test_can.addMotor(fl_h)
    test_can.addMotor(fl_t)
    test_can.addMotor(fl_c)
    test_can.addMotor(fr_h)
    test_can.addMotor(fr_t)
    test_can.addMotor(fr_c)

    print("please wait for a few seconds")

    retries, interval = int(2), 0.05
    rlh_check = test_can.switchControlMode(rl_h, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    rlt_check = test_can.switchControlMode(rl_t, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    rlc_check = test_can.switchControlMode(rl_c, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    rrh_check = test_can.switchControlMode(rr_h, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    rrt_check = test_can.switchControlMode(rr_t, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    rrc_check = test_can.switchControlMode(rr_c, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    wai_check = test_can.switchControlMode(wa_m, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    flh_check = test_can.switchControlMode(fl_h, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    flt_check = test_can.switchControlMode(fl_t, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    flc_check = test_can.switchControlMode(fl_c, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    frh_check = test_can.switchControlMode(fr_h, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    frt_check = test_can.switchControlMode(fr_t, Control_Type.MIT, max_retries=retries, retry_interval=interval)
    frc_check = test_can.switchControlMode(fr_c, Control_Type.MIT, max_retries=retries, retry_interval=interval)

    all_check = (rlh_check or rlt_check or rlc_check or
                 rrh_check or rrt_check or rrc_check or
                 wai_check or
                 flh_check or flt_check or flc_check or
                 frh_check or frt_check or frc_check)

    # print("rlh_check:", rlh_check)
    # print("rlt_check:", rlt_check)
    # print("rlc_check:", rlc_check)
    # print("rrh_check:", rrh_check)
    # print("rrt_check:", rrt_check)
    # print("rrc_check:", rrc_check)
    # print("wai_check:", wai_check)
    # print("flh_check:", flh_check)
    # print("flt_check:", flt_check)
    # print("flc_check:", flc_check)
    # print("frh_check:", frh_check)
    # print("frt_check:", frt_check)
    # print("frc_check:", frc_check)
    if rlh_check or rlt_check or rlc_check:
        position = int(0)  # 代表RL串口
        if not rlh_check:
            print("RL_hip init failed...(:з」∠)")
        if not rlt_check:
            print("RL_thigh init failed...(:з」∠)")
        if not rlc_check:
            print("RL_calf init failed...(:з」∠)")
        if rlh_check and rlt_check and rlc_check:
            print("RL_COM init succeed ! (๑・̀ㅂ・́)و✧")
        return position, com_port

    if rrh_check or rrt_check or rrc_check:
        position = int(1)  # 代表RR串口
        if not rrh_check:
            print("RR_hip init failed...(:з」∠)")
        if not rrt_check:
            print("RR_thigh init failed...(:з」∠)")
        if not rrc_check:
            print("RR_calf init failed...(:з」∠)")
        if rrh_check and rrt_check and rrc_check:
            print("RR_COM init succeed ! (๑・̀ㅂ・́)و✧")
        return position, com_port

    if wai_check:
        position = int(2)  # 代表waist串口
        print("waist_COM init succeed ! (๑・̀ㅂ・́)و✧")
        return position, com_port
    if not all_check:
        print("COM init failed...(:з」∠)")
        return int(-1), None

    if flh_check or flt_check or flc_check:
        position = int(3)  # 代表FL串口
        if not flh_check:
            print("FL_hip init failed...(:з」∠)")
        if not flt_check:
            print("FL_thigh init failed...(:з」∠)")
        if not flc_check:
            print("FL_calf init failed...(:з」∠)")
        if flh_check and flt_check and flc_check:
            print("FL_COM init succeed ! (๑・̀ㅂ・́)و✧")
        return position, com_port

    if frh_check or frt_check or frc_check:
        position = int(4)  # 代表FR串口
        if not frh_check:
            print("FR_hip init failed...(:з」∠)")
        if not frt_check:
            print("FR_thigh init failed...(:з」∠)")
        if not frc_check:
            print("FR_calf init failed...(:з」∠)")
        if frh_check and frt_check and frc_check:
            print("FR_COM init succeed ! (๑・̀ㅂ・́)و✧")
        return position, com_port

    del test_can, test_device

def dog_port_location():
    rl_port, rr_port, wa_port, fl_port, fr_port = None, None, None, None, None
    imu_port = find_port_by_pid(0xFFFF, 0xFFFF)
    if imu_port is None:
        RuntimeError("IMU connection lost")

    body_port = get_all_ports(0x4603, 0x2E88)
    position = np.full(5, -1)
    out_port = np.array([""] * 5, dtype='U10')

    if len(body_port) != int(5):
        RuntimeError("please check dog's connection")

    for k in range(5):
        print(f"正在定位COM口，这是第{k+1}次定位")
        position[k], out_port[k] = port_searcher(body_port[k])
        print("#############################")

    for j in range(5):
        if position[j] == -1:
            RuntimeError("please check dog's connection")
        if position[j] == 0:
            rl_port = out_port[j]
        if position[j] == 1:
            rr_port = out_port[j]
        if position[j] == 2:
            wa_port = out_port[j]
        if position[j] == 3:
            fl_port = out_port[j]
        if position[j] == 4:
            fr_port = out_port[j]

    if ((imu_port is not None) and (rl_port is not None) and (rr_port is not None) and
        (wa_port is not None) and (fl_port is not None) and (fr_port is not None)):
        return imu_port, rl_port, rr_port, wa_port, fl_port, fr_port
    else:
        RuntimeError("please check dog's connection")


vid = 0x2E88
pid = 0x4603
port_list = get_all_ports(pid, vid)

if __name__ == '__main__':
    # if port_list:
    #     print(f"找到 {len(port_list)} 个匹配的串口设备：")
    #     for i, port in enumerate(port_list):
    #         print(f"  {i + 1}. {port}")
    # else:
    #     print("未找到匹配的串口设备")
    #
    # print(f"类型：{type(port_list[0])}，值：{port_list[0]}")
    #
    # port_searcher('COM32')

    imu_port, rl_port, rr_port, wa_port, fl_port, fr_port = dog_port_location()

    print("imu_port:", imu_port)
    print("rl_port:", rl_port)
    print("rr_port:", rr_port)
    print("wa_port:", wa_port)
    print("fl_port:", fl_port)
    print("fr_port:", fr_port)

    pass
