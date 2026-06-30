// # Copyright (c) 2023-2025 TANGAIR
// # SPDX-License-Identifier: Apache-2.0
#include "Tangair_usb2can.h"

#include <algorithm>
#include <cstring>
#include <iomanip>

namespace
{
constexpr uint8_t kControlChannel = 1;
constexpr uint16_t kMsgId = P85MAX_DEFAULT_MSG_ID;

uint16_t read_u16_le(const uint8_t *data)
{
    return static_cast<uint16_t>(data[0] | (data[1] << 8));
}

void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = static_cast<uint8_t>(value & 0xFF);
    data[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

uint16_t float_to_u16(float value, float min_value, float max_value)
{
    return static_cast<uint16_t>(float_to_uint(value, min_value, max_value, 16));
}

void pack_special_command(uint8_t *slot, uint8_t command)
{
    std::memset(slot, 0xFF, 9);
    slot[9] = command;
}

void pack_control_command(uint8_t *slot, Motor_CAN_Send_Struct *motor)
{
    motor->kp = std::clamp(motor->kp, KP_MIN, KP_MAX);
    motor->kd = std::clamp(motor->kd, KD_MIN, KD_MAX);
    motor->position = std::clamp(motor->position, P_MIN, P_MAX);
    motor->speed = std::clamp(motor->speed, V_MIN, V_MAX);
    motor->torque = std::clamp(motor->torque, T_MIN, T_MAX);

    write_u16_le(&slot[0], float_to_u16(motor->position, P_MIN, P_MAX));
    write_u16_le(&slot[2], float_to_u16(motor->speed, V_MIN, V_MAX));
    write_u16_le(&slot[4], float_to_u16(motor->kp, KP_MIN, KP_MAX));
    write_u16_le(&slot[6], float_to_u16(motor->kd, KD_MIN, KD_MAX));
    write_u16_le(&slot[8], float_to_u16(motor->torque, T_MIN, T_MAX));
}

void init_tx_frame(FrameInfo *frame)
{
    frame->canID = P85MAX_HOST_CAN_ID;
    frame->frameType = STANDARD;
    frame->dataLength = FDCAN_64BYTES;
}
}

// 主函数循环
void Tangair_usb2can::Spin()
{
    while (all_thread_done_ != true)
    {
        sleep(1);
    }
    printf("~ ALL Exit ~\n");
}

Tangair_usb2can::Tangair_usb2can()
{
    running_ = true;
    all_thread_done_ = false;

    USB2CAN0_ = openUSBCAN("/dev/USB2CAN0");
    if (USB2CAN0_ == -1)
        std::cout << std::endl << "USB2CAN0 open INcorrect!!!" << std::endl;
    else
        std::cout << std::endl << "USB2CAN0 opened ,num=" << USB2CAN0_ << std::endl;

    int ret0 = configUSBCAN(USB2CAN0_, 1, FDCAN_BRS, FDCAN_1M, FDCAN_5M);
    std::cout << "USB2CAN0 channel1 config ret=" << ret0 << std::endl;
    ret0 = configUSBCAN(USB2CAN0_, 2, FDCAN_BRS, FDCAN_1M, FDCAN_5M);
    std::cout << "USB2CAN0 channel2 config ret=" << ret0 << std::endl;

    USB2CAN1_ = openUSBCAN("/dev/USB2CAN1");
    if (USB2CAN1_ == -1)
        std::cout << std::endl << "USB2CAN1 open INcorrect!!!" << std::endl;
    else
        std::cout << std::endl << "USB2CAN1 opened ,num=" << USB2CAN1_ << std::endl;

    int ret1 = configUSBCAN(USB2CAN1_, 1, FDCAN_BRS, FDCAN_1M, FDCAN_5M);
    std::cout << "USB2CAN1 channel1 config ret=" << ret1 << std::endl;
    ret1 = configUSBCAN(USB2CAN1_, 2, FDCAN_BRS, FDCAN_1M, FDCAN_5M);
    std::cout << "USB2CAN1 channel2 config ret=" << ret1 << std::endl;

    USB2CAN_CAN_Bus_Init();

    std::cout << std::endl
              << "USB2CAN P85MAX NODE INIT OK" << std::endl
              << "Control target: USB2CAN0 channel " << static_cast<int>(kControlChannel)
              << ", 6 motors in one 64-byte CANFD frame." << std::endl
              << std::endl;

    _CAN_RX_device_0_thread = std::thread(&Tangair_usb2can::CAN_RX_device_0_thread, this);
    _CAN_RX_device_1_thread = std::thread(&Tangair_usb2can::CAN_RX_device_1_thread, this);
    _CAN_TX_test_thread = std::thread(&Tangair_usb2can::CAN_TX_test_thread, this);
    _keyborad_input = std::thread(&Tangair_usb2can::keyborad_input, this);
}

Tangair_usb2can::~Tangair_usb2can()
{
    running_ = false;

    if (_CAN_RX_device_0_thread.joinable())
        _CAN_RX_device_0_thread.join();
    if (_CAN_RX_device_1_thread.joinable())
        _CAN_RX_device_1_thread.join();
    if (_CAN_TX_test_thread.joinable())
        _CAN_TX_test_thread.join();
    if (_keyborad_input.joinable())
        _keyborad_input.join();

    DISABLE_ALL_MOTOR(100);

    closeUSBCAN(USB2CAN0_);
    closeUSBCAN(USB2CAN1_);

    all_thread_done_ = true;
}

void Tangair_usb2can::CAN_RX_device_0_thread()
{
    can_dev0_rx_count = 0;
    can_dev0_rx_count_thread = 0;

    while (running_)
    {
        uint8_t channel = 0;
        FrameInfo info_rx;
        uint8_t data_rx[64] = {0};

        can_dev0_rx_count_thread++;
        int recieve_re = readUSBCAN(USB2CAN0_, &channel, &info_rx, data_rx, 1e6);

        if (recieve_re != -1)
        {
            can_dev0_rx_count++;
            if (channel == 1)
                Decode_P85MAX_Status(info_rx.canID, data_rx, &USB2CAN0_CAN_Bus_1);
            else if (channel == 2)
                Decode_P85MAX_Status(info_rx.canID, data_rx, &USB2CAN0_CAN_Bus_2);
        }
    }

    std::cout << "CAN_RX_device_0_thread Exit~~" << std::endl;
}

void Tangair_usb2can::CAN_RX_device_1_thread()
{
    can_dev1_rx_count = 0;
    can_dev1_rx_count_thread = 0;

    while (running_)
    {
        uint8_t channel = 0;
        FrameInfo info_rx;
        uint8_t data_rx[64] = {0};

        can_dev1_rx_count_thread++;
        int recieve_re = readUSBCAN(USB2CAN1_, &channel, &info_rx, data_rx, 1e6);

        if (recieve_re != -1)
        {
            can_dev1_rx_count++;
            if (channel == 1)
                Decode_P85MAX_Status(info_rx.canID, data_rx, &USB2CAN1_CAN_Bus_1);
            else if (channel == 2)
                Decode_P85MAX_Status(info_rx.canID, data_rx, &USB2CAN1_CAN_Bus_2);
        }
    }

    std::cout << "CAN_RX_device_1_thread Exit~~" << std::endl;
}

void Tangair_usb2can::CAN_TX_test_thread()
{
    uint32_t tx_count = 0;
    speed_input = 0;
    std::this_thread::sleep_for(std::chrono::microseconds(5000));

    for (auto &motor : USB2CAN0_CAN_Bus_1.motor_send)
    {
        motor.position = 0.0f;
        motor.speed = 0.0f;
        motor.torque = 0.0f;
        motor.kp = 0.0f;
        motor.kd = 5.0f;
    }
    for (size_t i = 0; i < 10; i++)
    {
       ENABLE_ALL_MOTOR(1000);
    }

    speed_input=5;

    while (running_)
    {
        if (std::abs(speed_input) <= 65)
        {
            for (auto &motor : USB2CAN0_CAN_Bus_1.motor_send)
                motor.speed = static_cast<float>(speed_input);
        }


        CAN_TX_ALL_MOTOR(1000);
        tx_count++;

        if (tx_count % 100 == 0)
        {
            configUSBCAN(USB2CAN0_, 1, FDCAN_BRS, FDCAN_1M, FDCAN_5M);
        }
        

        if (tx_count % 1000 == 0)
        {
            const auto &rx = USB2CAN0_CAN_Bus_1.motor_recieve;
            std::cout << std::endl;
            for (size_t i = 0; i < rx.size(); ++i)
            {
                std::cout << "M" << (i + 1)
                          << " pos=" << rx[i].current_position_f
                          << " rad, vel=" << rx[i].current_speed_f
                          << " rad/s, torque=" << rx[i].current_torque_f
                          << " Nm, temp=" << rx[i].current_temperature_f
                          << " C, voltage=" << static_cast<int>(rx[i].current_voltage)
                          << " V, status=0x" << std::hex << static_cast<int>(rx[i].status)
                          << std::dec << std::endl;
            }
            std::cout << "tx_count=" << tx_count
                      << " can_dev0_rx_count=" << can_dev0_rx_count
                      << " can_dev1_rx_count=" << can_dev1_rx_count << std::endl;
        }
    }

    std::cout << "CAN_TX_test_thread Exit~~" << std::endl;
    std::cout << std::endl
              << "----------------请输入任意数字，按回车，以结束键盘进程----------------------"
              << std::endl
              << std::endl;
}

void Tangair_usb2can::keyborad_input()
{
    while (running_)
    {
        std::cin >> speed_input;
        std::cout << "speed_input=" << speed_input << std::endl;
    }
    std::cout << "keyborad_input_thread Exit~~" << std::endl;
}

void Tangair_usb2can::USB2CAN_CAN_Bus_inti_set(USB2CAN_CAN_Bus_Struct *CAN_Bus)
{
    for (size_t i = 0; i < CAN_Bus->motor_send.size(); ++i)
    {
        auto &tx = CAN_Bus->motor_send[i];
        tx.id = static_cast<uint8_t>(i + 1);
        tx.position = 0.0f;
        tx.speed = 0.0f;
        tx.kp = 0.0f;
        tx.kd = 1.0f;
        tx.torque = 0.0f;
        tx.max_position = P_MAX;
        tx.min_position = P_MIN;

        CAN_Bus->motor_recieve[i] = {};
    }
}

void Tangair_usb2can::USB2CAN_CAN_Bus_Init()
{
    USB2CAN_CAN_Bus_inti_set(&USB2CAN0_CAN_Bus_1);
    USB2CAN_CAN_Bus_inti_set(&USB2CAN0_CAN_Bus_2);
    USB2CAN_CAN_Bus_inti_set(&USB2CAN1_CAN_Bus_1);
    USB2CAN_CAN_Bus_inti_set(&USB2CAN1_CAN_Bus_2);
}

void Tangair_usb2can::Motor_Enable(int32_t dev, uint8_t channel, USB2CAN_CAN_Bus_Struct *CAN_Bus)
{
    init_tx_frame(&txMsg_CAN);
    std::memset(Data_CAN, 0, sizeof(Data_CAN));
    write_u16_le(&Data_CAN[0], kMsgId);

    for (size_t i = 0; i < CAN_Bus->motor_send.size(); ++i)
        pack_special_command(&Data_CAN[2 + i * 10], 0xFC);

    sendUSBCAN(dev, channel, &txMsg_CAN, Data_CAN);
}

void Tangair_usb2can::Motor_Disable(int32_t dev, uint8_t channel, USB2CAN_CAN_Bus_Struct *CAN_Bus)
{
    init_tx_frame(&txMsg_CAN);
    std::memset(Data_CAN, 0, sizeof(Data_CAN));
    write_u16_le(&Data_CAN[0], kMsgId);

    for (size_t i = 0; i < CAN_Bus->motor_send.size(); ++i)
        pack_special_command(&Data_CAN[2 + i * 10], 0xFD);

    sendUSBCAN(dev, channel, &txMsg_CAN, Data_CAN);
}

void Tangair_usb2can::Motor_Zero(int32_t dev, uint8_t channel, USB2CAN_CAN_Bus_Struct *CAN_Bus)
{
    init_tx_frame(&txMsg_CAN);
    std::memset(Data_CAN, 0, sizeof(Data_CAN));
    write_u16_le(&Data_CAN[0], kMsgId);

    for (size_t i = 0; i < CAN_Bus->motor_send.size(); ++i)
        pack_special_command(&Data_CAN[2 + i * 10], 0xEF);

    sendUSBCAN(dev, channel, &txMsg_CAN, Data_CAN);
}

void Tangair_usb2can::CAN_Send_Control(int32_t dev, uint8_t channel, USB2CAN_CAN_Bus_Struct *CAN_Bus)
{
    init_tx_frame(&txMsg_CAN);
    std::memset(Data_CAN, 0, sizeof(Data_CAN));
    write_u16_le(&Data_CAN[0], kMsgId);

    for (size_t i = 0; i < CAN_Bus->motor_send.size(); ++i)
        pack_control_command(&Data_CAN[2 + i * 10], &CAN_Bus->motor_send[i]);

    sendUSBCAN(dev, channel, &txMsg_CAN, Data_CAN);
}

void Tangair_usb2can::Motor_Passive_SET(int32_t dev, uint8_t channel, USB2CAN_CAN_Bus_Struct *CAN_Bus)
{
    for (auto &motor : CAN_Bus->motor_send)
    {
        motor.speed = 0.0f;
        motor.kp = 0.0f;
        motor.kd = 2.0f;
        motor.torque = 0.0f;
    }

    CAN_Send_Control(dev, channel, CAN_Bus);
}

void Tangair_usb2can::Decode_P85MAX_Status(uint32_t can_id, const uint8_t *data, USB2CAN_CAN_Bus_Struct *CAN_Bus)
{
    if (can_id < 1 || can_id > P85MAX_MOTOR_NUM)
        return;

    auto &rx = CAN_Bus->motor_recieve[can_id - 1];
    rx.msg_id = read_u16_le(&data[0]);
    rx.current_position = read_u16_le(&data[2]);
    rx.current_speed = read_u16_le(&data[4]);
    rx.current_torque = read_u16_le(&data[6]);
    rx.current_temperature = data[8];
    rx.status = data[9];
    rx.current_voltage = data[10];
    rx.reserved = data[11];

    rx.current_position_f = uint_to_float(rx.current_position, P_MIN, P_MAX, 16);
    rx.current_speed_f = uint_to_float(rx.current_speed, V_MIN, V_MAX, 16);
    rx.current_torque_f = uint_to_float(rx.current_torque, T_MIN, T_MAX, 16);
    rx.current_temperature_f = static_cast<float>(rx.current_temperature) - 40.0f;
}

void Tangair_usb2can::ENABLE_ALL_MOTOR(int delay_us)
{
    Motor_Enable(USB2CAN0_, kControlChannel, &USB2CAN0_CAN_Bus_1);
    std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
}

void Tangair_usb2can::DISABLE_ALL_MOTOR(int delay_us)
{
    Motor_Disable(USB2CAN0_, kControlChannel, &USB2CAN0_CAN_Bus_1);
    std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
}

void Tangair_usb2can::ZERO_ALL_MOTOR(int delay_us)
{
    Motor_Zero(USB2CAN0_, kControlChannel, &USB2CAN0_CAN_Bus_1);
    std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
}

void Tangair_usb2can::PASSIVE_ALL_MOTOR(int delay_us)
{
    Motor_Passive_SET(USB2CAN0_, kControlChannel, &USB2CAN0_CAN_Bus_1);
    std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
}

void Tangair_usb2can::CAN_TX_ALL_MOTOR(int delay_us)
{
    CAN_Send_Control(USB2CAN0_, kControlChannel, &USB2CAN0_CAN_Bus_1);
    std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
}

int float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    if (x > x_max)
        x = x_max;
    else if (x < x_min)
        x = x_min;
    return static_cast<int>(std::lround((x - offset) * static_cast<float>((1 << bits) - 1) / span));
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

// # Copyright (c) 2023-2025 TANGAIR
// # SPDX-License-Identifier: Apache-2.0
