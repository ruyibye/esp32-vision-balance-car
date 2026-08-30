# ESP32-S3 视觉巡线自平衡小车

一个由 ESP32-S3 主控、ESP32-CAM 视觉模块和 Web Bluetooth 上位机组成的两轮自平衡小车项目。项目包含传感器采集、三环控制、视觉循线、无线调参和实时遥测等功能。

## 项目结构

```text
BalanceCar/       ESP32-S3 主控固件
LineCamera/       ESP32-CAM 视觉循线固件
BLE_UI.html       Web Bluetooth 调参与遥控上位机
```

## 系统架构

```text
ESP32-CAM
  摄像头采集 -> 灰度/二值化 -> 中心线与航向角计算
       | I2C 从机，地址 0x52
       v
ESP32-S3 主控
  MPU6050 姿态 + 编码器测速 -> 直立/速度/转向三环控制 -> TB6612 电机
       ^
       | BLE Nordic UART Service
       v
Web Bluetooth 上位机
```

## 主要功能

- 基于 MPU6050 和编码器的直立环、速度环、转向环控制
- PID 参数、PWM 死区和电机限幅配置
- ESP32-CAM 黑色赛道识别与 I2C 结果回传
- BLE 遥控、参数调节、实时状态遥测和 NVS 参数保存
- 倾倒保护、IMU 读取失败停机等安全逻辑

## 硬件与软件

- 主控：ESP32-S3
- 视觉模块：ESP32-CAM
- 姿态传感器：MPU6050
- 电机驱动：TB6612
- 开发环境：Arduino IDE、Arduino-ESP32 Core
- 通信：I2C、BLE Nordic UART Service

## 编译与烧录

1. 安装 Arduino IDE 和 Arduino-ESP32 开发板支持包。
2. 打开 `BalanceCar/BalanceCar.ino`，选择 ESP32-S3 开发板并烧录主控固件。
3. 打开 `LineCamera/LineCamera.ino`，选择对应 ESP32-CAM 开发板并烧录视觉固件。
4. 确认两块板的 I2C SDA、SCL 和供电连接，再打开 `BLE_UI.html` 使用 Web Bluetooth 连接小车。

## 测试记录

- 10 m 环形赛道双圈用时：31 s
- 校内实习项目 64 组中排名：第 12

测试环境、参数和演示视频将在整理后补充。
