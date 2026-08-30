/**
 * @file Config.h
 * @brief 平衡车项目全局配置头文件
 * 
 * 集中定义所有硬件引脚、运行参数、PID参数、视觉循线、蓝牙通信等配置。
 * 适用于ESP32-S3主控 + MPU6050陀螺仪 + TB6612电机驱动 + 编码器 + 摄像头循线模块。
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ESP Arduino版本兼容性检测
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// 平台校验：必须是ESP32 Arduino核心
#ifndef ARDUINO_ARCH_ESP32
#error "This project requires the Espressif ESP32 Arduino core."
#endif

// 目标芯片警告：推荐ESP32-S3
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#warning "This project is intended for ESP32-S3. Select an ESP32-S3 board in Arduino IDE."
#endif

//==================================================================
// 1. 串口配置
//==================================================================
#define SERIAL_BAUDRATE       115200   // 串口波特率
#define DEBUG_SERIAL          Serial   // 调试串口对象

//==================================================================
// 2. MPU6050 I2C配置
//==================================================================
#define I2C_SDA_PIN           8        // I2C数据线GPIO
#define I2C_SCL_PIN           9        // I2C时钟线GPIO
#define I2C_FREQUENCY         400000   // I2C时钟频率：400kHz（快速模式）
#define I2C_TIMEOUT_MS        5        // I2C超时时间（毫秒）
#define MPU6050_ADDRESS       0x68     // MPU6050设备地址（AD0引脚接低电平）

//==================================================================
// 3. TB6612 电机驱动引脚
//==================================================================
#define MOTOR_L_AIN1          4        // 左电机方向输入1
#define MOTOR_L_AIN2          5        // 左电机方向输入2
#define MOTOR_L_PWM           6        // 左电机PWM输出
#define MOTOR_R_BIN1          7        // 右电机方向输入1
#define MOTOR_R_BIN2          13       // 右电机方向输入2
#define MOTOR_R_PWM           16       // 右电机PWM输出
#define MOTOR_STBY            17       // 驱动芯片待机引脚（HIGH=工作，LOW=待机）
#define PWM_RESOLUTION        10       // PWM分辨率：10位（0~1023）

//==================================================================
// 4. 编码器引脚
//==================================================================
// 引脚选择原则：避开电机引脚、I2C引脚、USB(GPIO19/20)、启动引脚(GPIO0/45/46)、
// PSRAM相关引脚(GPIO35/36/37)，使用空闲的排针GPIO
#define ENCODER_L_A           38       // 左编码器A相
#define ENCODER_L_B           39       // 左编码器B相
#define ENCODER_R_A           40       // 右编码器A相
#define ENCODER_R_B           41       // 右编码器B相
#define ENCODER_L_A_PIN       ENCODER_L_A
#define ENCODER_L_B_PIN       ENCODER_L_B
#define ENCODER_R_A_PIN       ENCODER_R_A
#define ENCODER_R_B_PIN       ENCODER_R_B

// 编码器方向符号：只影响速度反馈显示，不影响电机转向
// 轮子正转但速度显示为负时，翻转对应符号
#define ENCODER_L_SIGN        1        // 左编码器方向系数
#define ENCODER_R_SIGN        -1       // 右编码器方向系数

//==================================================================
// 5. 运行时参数配置
//==================================================================
#define PWM_FREQUENCY         20000    // PWM频率：20kHz（人耳听不到，避免啸叫）
#define PWM_MAX_DUTY          ((1 << PWM_RESOLUTION) - 1)  // PWM最大占空比 = 1023
#define MOTOR_PWM_LIMIT       650      // 电机PWM限幅（防止过流）
#define MOTOR_PWM_SLEW_STEP   25       // PWM斜率限制：每周期最大变化量（防止电流突变）
#define MOTOR_L_DEADBAND      80.0f    // 左电机死区补偿值（PWM低于此值电机不转）
#define MOTOR_R_DEADBAND      95.0f    // 右电机死区补偿值
#define CONTROL_PERIOD_US     5000     // 直立控制周期：5ms（200Hz）
#define SPEED_PERIOD_MS       20       // 速度环周期：20ms（50Hz）
#define TELEMETRY_PERIOD_MS   100      // 遥测打印周期：100ms
#define FALL_ANGLE_LIMIT_DEG  45.0f    // 倾倒角度阈值（超过此角度判定为摔倒，停机保护）
#define MECHANICAL_ZERO_ANGLE_DEG 0.0f // 机械零点角度（平衡时的基准角度）
#define STATUS_LED_PIN        -1       // 状态LED引脚（-1表示未使用）
#define MOTOR_L_INVERT        false    // 左电机反转标志
#define MOTOR_R_INVERT        false    // 右电机反转标志

//==================================================================
// 6. 视觉循线摄像头（I2C从机读取）
//==================================================================
#define CAMERA_I2C_ADDRESS        0x52  // 摄像头模块I2C从机地址
#define CAMERA_READ_INTERVAL_MS   50    // 摄像头读取间隔：50ms（20Hz）
#define CAMERA_MIN_CONFIDENCE     25    // 最低有效置信度（低于此值视为无效）

// 摄像头读取错误码
#define CAMERA_ERROR_OK           0
#define CAMERA_ERROR_NOT_INITIALIZED 240
#define CAMERA_ERROR_BAD_ARGUMENT 241
#define CAMERA_ERROR_RX_SHORT     242
#define CAMERA_ERROR_DISABLED     243

// 循线功能开关与参数
#define LINE_FOLLOW_ENABLED       1     // 循线功能总开关
#define LINE_FOLLOW_CENTER_KP     0.8f  // 横向偏移比例系数
#define LINE_FOLLOW_HEADING_KP    1.2f  // 航向角比例系数
#define LINE_FOLLOW_CURVE_GAIN    0.0f  // 弯道增益（弯道越大转向越强）
#define LINE_FOLLOW_TURN_SIGN     -1.0f // 转向方向符号（摄像头安装方向不同需调整）
#define LINE_FOLLOW_TURN_MAX      180.0f // 最大转向量限幅
#define LINE_FOLLOW_AUTO_SPEED    0     // 自动变速开关（根据弯道类型自动调速）

// 不同赛道类型对应的目标速度
#define LINE_SPEED_STRAIGHT       450.0f  // 直道速度
#define LINE_SPEED_GENTLE_CURVE   65.0f   // 缓弯速度
#define LINE_SPEED_SHARP_CURVE    45.0f   // 急弯速度
#define LINE_SPEED_U_TURN         25.0f   // 掉头速度

//==================================================================
// 7. BLE蓝牙通信配置
//==================================================================
// ESP32-S3仅支持BLE（低功耗蓝牙），不支持经典蓝牙SPP
#define COMMS_DEVICE_NAME     "Balance Car-06"  // 设备名称
#define COMMS_BLUETOOTH_NAME  COMMS_DEVICE_NAME

// Nordic UART Service (NUS) UUID - 标准蓝牙串口服务
#define COMMS_BLE_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define COMMS_BLE_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // 接收特征
#define COMMS_BLE_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // 发送特征

#define COMMS_BLE_NOTIFY_PERIOD_MS 100      // 遥测通知周期
#define COMMS_BLE_TX_CHUNK_SIZE 20           // 每包最大字节数（BLE限制）
#define COMMS_BLE_TX_CHUNK_INTERVAL_MS 2     // 分包发送间隔
#define COMMS_KEEP_RUNNING_ON_DISCONNECT 1   // 蓝牙断开后是否保持运行

#define PREFERENCES_NAMESPACE "balance"      // NVS存储命名空间

// 停机原因枚举值
#define STOP_REASON_NONE      0   // 正常运行
#define STOP_REASON_RUN_OFF   1   // 手动停止
#define STOP_REASON_IMU_FAIL  2   // IMU读取失败
#define STOP_REASON_FALL      3   // 摔倒保护

// 上电自动循迹开关：1=上电立即进入循线模式，0=静止平衡等待指令
#define AUTO_START_LINE_FOLLOW    0
#define AUTO_START_LINE_SPEED    450.0f

//----------------------------------------------------------------------------------------------------------------------------------------

/**
 * @brief 平衡车控制参数结构体
 * 
 * 包含所有可调节的运行参数，可通过蓝牙实时修改，支持NVS持久化存储。
 */
struct BalanceParams {
  float balanceKp = 50.0f;          // 直立环比例系数
  float balanceKd = 2.3f;           // 直立环微分系数（角速度反馈）
  float speedKp = 0.01f;            // 速度环比例系数
  float speedKi = 0.0001f;          // 速度环积分系数
  float turnKp = 0.7f;              // 转向环比例系数
  float angleOffset = MECHANICAL_ZERO_ANGLE_DEG;  // 角度零点偏移（机械零点校准）
  float targetSpeed = AUTO_START_LINE_SPEED;      // 目标速度（编码器计数/秒）
  float targetTurn = 0.0f;          // 目标转向量
  float deadband = (MOTOR_L_DEADBAND + MOTOR_R_DEADBAND) * 0.5f;  // 平均死区
  float leftDeadband = MOTOR_L_DEADBAND;    // 左电机死区
  float rightDeadband = MOTOR_R_DEADBAND;   // 右电机死区
  float motorSign = 1.0f;            // 电机方向整体符号
  float speedSign = 1.0f;            // 速度反馈方向符号
  float motorPwmLimit = MOTOR_PWM_LIMIT;    // PWM限幅
  float motorSlewStep = MOTOR_PWM_SLEW_STEP; // PWM斜率限制
  float fallAngleLimit = FALL_ANGLE_LIMIT_DEG; // 倾倒保护角度
  int axis = 0;                      // 平衡轴选择：0=X轴，1=Y轴
  bool visionEnabled = LINE_FOLLOW_ENABLED != 0;      // 视觉循线使能
  bool visionAutoSpeed = LINE_FOLLOW_AUTO_SPEED != 0;  // 视觉自动变速使能
};

/**
 * @brief 遥测数据结构体
 * 
 * 实时运行状态数据，通过蓝牙周期性发送到上位机。
 */
struct BalanceTelemetry {
  bool imuOk = false;               // IMU是否正常工作
  bool running = false;             // 平衡控制是否运行中
  bool fallen = false;              // 是否判定摔倒
  uint8_t stopReason = STOP_REASON_NONE;  // 停机原因
  
  float angle = 0.0f;               // 当前倾角（度）
  float gyroRate = 0.0f;            // 当前角速度（度/秒）
  float speed = 0.0f;               // 平均速度
  float leftSpeed = 0.0f;           // 左轮速度
  float rightSpeed = 0.0f;          // 右轮速度
  float speedTargetAngle = 0.0f;    // 速度环输出的目标角度
  
  float pwm = 0.0f;                 // 直立环PWM输出
  int leftPwm = 0;                  // 左轮实际PWM
  int rightPwm = 0;                 // 右轮实际PWM
  
  long leftCount = 0;               // 左编码器累计计数
  long rightCount = 0;              // 右编码器累计计数
  
  uint32_t loopUs = 0;              // 控制循环耗时（微秒）
  
  // 摄像头循线相关
  bool cameraReadOk = false;        // 摄像头I2C读取是否成功
  bool cameraOk = false;            // 摄像头数据是否有效（读取成功+置信度达标）
  uint8_t cameraError = CAMERA_ERROR_NOT_INITIALIZED;  // 摄像头错误码
  uint8_t cameraReceived = 0;       // 实际接收到的字节数
  uint32_t cameraOkCount = 0;       // 读取成功累计次数
  uint32_t cameraFailCount = 0;     // 读取失败累计次数
  uint32_t cameraAgeMs = 0;         // 距上次成功读取的时间
  
  int lineHeading = 0;              // 赛道航向角（度）
  int lineOffset = 0;               // 赛道横向偏移（像素）
  int lineType = 0;                 // 赛道类型（0直~3急弯）
  int lineConfidence = 0;           // 检测置信度（0~100）
  float lineTurn = 0.0f;            // 计算出的转向量
};

#endif
