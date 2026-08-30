/**
 * @file BalanceCar.ino
 * @brief ESP32-S3 两轮自平衡小车主程序（支持摄像头视觉循迹）
 * @note 完全兼容原版无注释底层逻辑，宏/结构体/函数与旧工程统一，无新增自定义宏
 *
 * 控制架构：串级三环PID
 * 1. 直立内环PD：5ms周期，基于IMU角度+角速度输出基础平衡PWM
 * 2. 速度外环PI：20ms周期，编码器测速，输出目标倾斜角度
 * 3. 转向P环：根据摄像头/蓝牙指令生成左右轮差速
 * 辅助模块：
 * - MPU6050 六轴姿态采集
 * - 正交编码器速度采集（外部中断）
 * - I2C视觉摄像头循线解算
 * - BLE蓝牙参数调试、遥控、恢复默认
 * - NVS非易失存储，断电保存PID/硬件参数
 * 安全保护：
 * - 倾角过大自动停机防摔倒
 * - IMU读取失败紧急停机
 */
#include <Arduino.h>
#include <Preferences.h>
#include "Config.h"
#include "PID.h"
#include "Motor.h"
#include "MPU6050.h"
#include "Camera.h"
#include "BluetoothComms.h"

// ===================== 全局实例对象 =====================
BalanceParams params;                    // 整车控制参数（PID、死区、限位、反转标识）
BalanceTelemetry telemetry;              // 实时遥测数据（角度、速度、PWM、摄像头信息）
MotorDriver motors;                      // TB6612电机驱动实例
BalanceMPU6050 imu;                      // MPU6050姿态传感器
BluetoothComms comms;                    // BLE蓝牙通信交互
PIDController speedPid;                  // 速度环PI控制器
Preferences preferences;                 // NVS闪存读写工具

// ===================== 编码器全局计数（中断修改必须volatile） =====================
volatile long encoderLeftCount = 0;      // 左轮编码器累计脉冲
volatile long encoderRightCount = 0;     // 右轮编码器累计脉冲

// 速度环缓存，保存上一周期编码器数值用于计算差值
long lastSpeedLeft = 0;
long lastSpeedRight = 0;

// 各循环计时时间戳
uint32_t lastControlUs = 0;    // 直立控制循环计时
uint32_t lastSpeedMs = 0;      // 速度环更新计时
uint32_t lastTelemetryMs = 0;  // 串口打印遥测计时
uint32_t lastCameraMs = 0;     // 摄像头数据读取计时

CameraDetection cameraDetection = {0, 128, 0, 0}; // 摄像头检测结果缓存

/**
 * @brief 判断是否配置了左轮编码器
 * @return true 存在编码器引脚，false 未配置
 */
bool hasLeftEncoder() {
  return ENCODER_L_A_PIN >= 0 && ENCODER_L_B_PIN >= 0;
}

/**
 * @brief 判断是否配置了右轮编码器
 * @return true 存在编码器引脚，false 未配置
 */
bool hasRightEncoder() {
  return ENCODER_R_A_PIN >= 0 && ENCODER_R_B_PIN >= 0;
}

/**
 * @brief 左轮编码器A相中断服务函数
 * IRAM_ATTR：放入高速内存，避免中断卡顿
 * 正交解码：AB相电平对比判断正反转，脉冲±1
 */
void IRAM_ATTR onLeftEncoderA() {
  encoderLeftCount += (digitalRead(ENCODER_L_A_PIN) == digitalRead(ENCODER_L_B_PIN)) ? 1 : -1;
}

/**
 * @brief 右轮编码器A相中断服务函数
 */
void IRAM_ATTR onRightEncoderA() {
  encoderRightCount += (digitalRead(ENCODER_R_A_PIN) == digitalRead(ENCODER_R_B_PIN)) ? 1 : -1;
}

/**
 * @brief 初始化编码器引脚与外部中断
 * 引脚配置上拉输入，A相上升/下降沿触发中断
 */
void setupEncoders() {
  if (hasLeftEncoder()) {
    pinMode(ENCODER_L_A_PIN, INPUT_PULLUP);
    pinMode(ENCODER_L_B_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER_L_A_PIN), onLeftEncoderA, CHANGE);
  }

  if (hasRightEncoder()) {
    pinMode(ENCODER_R_A_PIN, INPUT_PULLUP);
    pinMode(ENCODER_R_B_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER_R_A_PIN), onRightEncoderA, CHANGE);
  }
}

/**
 * @brief 从NVS闪存读取全部控制参数
 * @note 读取失败时，使用params当前值作为默认，无需额外DEFAULT宏
 * 读取后对参数做合理范围约束，防止非法数值
 */
void loadParams() {
  preferences.begin(PREFERENCES_NAMESPACE, false);
  params.balanceKp = preferences.getFloat("bKp", params.balanceKp);
  params.balanceKd = preferences.getFloat("bKd", params.balanceKd);
  params.speedKp = preferences.getFloat("sKp", params.speedKp);
  params.speedKi = preferences.getFloat("sKi", params.speedKi);
  params.turnKp = preferences.getFloat("tKp", params.turnKp);
  params.angleOffset = MECHANICAL_ZERO_ANGLE_DEG;
  params.deadband = preferences.getFloat("deadband", params.deadband);
  params.leftDeadband = preferences.getFloat("deadL", params.leftDeadband);
  params.rightDeadband = preferences.getFloat("deadR", params.rightDeadband);
  params.motorSign = preferences.getFloat("mSign", params.motorSign);
  params.speedSign = preferences.getFloat("vSign", params.speedSign);
  params.motorPwmLimit = preferences.getFloat("pwmLimit", params.motorPwmLimit);
  params.motorSlewStep = preferences.getFloat("slew", params.motorSlewStep);
  params.fallAngleLimit = preferences.getFloat("fall", params.fallAngleLimit);
  params.axis = preferences.getInt("axis", params.axis);
  params.visionEnabled = preferences.getBool("vision", params.visionEnabled);
  params.visionAutoSpeed = preferences.getBool("autoV", params.visionAutoSpeed);
  preferences.end();

  // 参数限幅，防止超出硬件合理区间
  params.motorPwmLimit = constrain(params.motorPwmLimit, 0.0f, (float)PWM_MAX_DUTY);
  params.motorSlewStep = constrain(params.motorSlewStep, 1.0f, (float)PWM_MAX_DUTY);
  params.leftDeadband = constrain(params.leftDeadband, 0.0f, 250.0f);
  params.rightDeadband = constrain(params.rightDeadband, 0.0f, 250.0f);
  params.deadband = (params.leftDeadband + params.rightDeadband) * 0.5f;
  params.fallAngleLimit = constrain(params.fallAngleLimit, 10.0f, 85.0f);
  params.axis = params.axis == 0 ? 0 : 1;
}

/**
 * @brief 将当前全部参数写入NVS闪存持久保存
 * 键名与loadParams一一对应，断电不丢失
 */
void saveParams() {
  preferences.begin(PREFERENCES_NAMESPACE, false);
  preferences.putFloat("bKp", params.balanceKp);
  preferences.putFloat("bKd", params.balanceKd);
  preferences.putFloat("sKp", params.speedKp);
  preferences.putFloat("sKi", params.speedKi);
  preferences.putFloat("tKp", params.turnKp);
  preferences.putFloat("deadband", params.deadband);
  preferences.putFloat("deadL", params.leftDeadband);
  preferences.putFloat("deadR", params.rightDeadband);
  preferences.putFloat("mSign", params.motorSign);
  preferences.putFloat("vSign", params.speedSign);
  preferences.putFloat("pwmLimit", params.motorPwmLimit);
  preferences.putFloat("slew", params.motorSlewStep);
  preferences.putFloat("fall", params.fallAngleLimit);
  preferences.putInt("axis", params.axis);
  preferences.putBool("vision", params.visionEnabled);
  preferences.putBool("autoV", params.visionAutoSpeed);
  preferences.end();
}

/**
 * @brief 电机死区补偿函数
 * 低PWM区间电机不启动，叠加补偿值消除静止盲区
 * @param value 原始平衡PWM浮点值
 * @param deadband 单侧死区补偿数值
 * @return 补偿+限幅后的整型PWM输出
 */
int applyDeadband(float value, float deadband) {
  // 绝对值极小直接归零，避免抖动
  if (fabsf(value) < 0.5f) {
    return 0;
  }

  // 判断正负方向，叠加死区补偿
  const float sign = value > 0.0f ? 1.0f : -1.0f;
  const float compensation = constrain(deadband, 0.0f, 250.0f);
  const float withDeadband = sign * (fabsf(value) + compensation);
  // 读取硬件最大PWM并限幅
  const int pwmLimit = constrain((int)lroundf(params.motorPwmLimit), 0, motors.maxDuty());
  return constrain((int)lroundf(withDeadband), -pwmLimit, pwmLimit);
}

/**
 * @brief PWM斜率渐变限制，抑制电机冲击电流、机械抖动
 * 限制单次控制周期PWM最大变化步长
 * @param current 当前输出PWM
 * @param target 计算得出的目标PWM
 * @return 渐变限幅后新PWM值
 */
int slewPwm(int current, int target) {
  const int step = max(1, (int)lroundf(params.motorSlewStep));
  if (target > current + step) {
    return current + step;
  }
  if (target < current - step) {
    return current - step;
  }
  return target;
}

/**
 * @brief 停机原因码转Flash字符串，节省RAM内存
 * @param reason 停机枚举标识
 * @return F()存储的静态文本
 */
const __FlashStringHelper *stopReasonText(uint8_t reason) {
  switch (reason) {
    case STOP_REASON_RUN_OFF:
      return F("run off");
    case STOP_REASON_IMU_FAIL:
      return F("imu fail");
    case STOP_REASON_FALL:
      return F("tilt");
    default:
      return F("none");
  }
}

/**
 * @brief 记录停机原因，仅首次停机覆盖，保留原始故障类型
 * @param reason 故障停机标识
 */
void setStopReason(uint8_t reason) {
  if (telemetry.stopReason == reason) {
    return;
  }
  telemetry.stopReason = reason;
  DEBUG_SERIAL.print("stop reason:");
  DEBUG_SERIAL.println(stopReasonText(reason));
}

/**
 * @brief 整车安全停机函数
 * 清空PWM、重置PID、标记停止运行、电机刹车待机
 * @param reason 触发停机的故障类型
 */
void stopBalanceControl(uint8_t reason) {
  setStopReason(reason);
  telemetry.running = false;
  telemetry.leftPwm = 0;
  telemetry.rightPwm = 0;
  telemetry.pwm = 0.0f;
  telemetry.speedTargetAngle = 0.0f;
  speedPid.reset();
  motors.stop();
}

/**
 * @brief 速度环PI更新，SPEED_PERIOD_MS固定周期执行
 * 逻辑：编码器差值计算瞬时速度 → 一阶低通滤波平滑噪声 → PI输出目标倾斜角度
 * @param nowMs 当前系统毫秒时间戳
 */
void updateSpeedLoop(uint32_t nowMs) {
  // 周期过滤，未到更新时间直接退出
  if (nowMs - lastSpeedMs < SPEED_PERIOD_MS) {
    return;
  }
  const float dt = (nowMs - lastSpeedMs) / 1000.0f;
  lastSpeedMs = nowMs;

  // 关中断读取编码器脉冲，防止数据错乱
  long left = 0;
  long right = 0;
  noInterrupts();
  left = encoderLeftCount;
  right = encoderRightCount;
  interrupts();

  // 计算本周期脉冲增量
  const long dLeft = left - lastSpeedLeft;
  const long dRight = right - lastSpeedRight;
  lastSpeedLeft = left;
  lastSpeedRight = right;

  // 保存总脉冲至遥测
  telemetry.leftCount = left;
  telemetry.rightCount = right;

  // 未运行时速度全部清零，重置积分
  if (!telemetry.running) {
    telemetry.speed = 0.0f;
    telemetry.leftSpeed = 0.0f;
    telemetry.rightSpeed = 0.0f;
    speedPid.reset();
    telemetry.speedTargetAngle = 0.0f;
    return;
  }

  // 左右轮瞬时速度计算 + EMA低通滤波 0.25新值 0.75历史值
  if (hasLeftEncoder() && hasRightEncoder() && dt > 0.0f) {
    const float leftSpeed = (float)dLeft * ENCODER_L_SIGN / dt * params.speedSign;
    const float rightSpeed = (float)dRight * ENCODER_R_SIGN / dt * params.speedSign;
    const float rawSpeed = (leftSpeed + rightSpeed) * 0.5f;
    telemetry.leftSpeed = 0.75f * telemetry.leftSpeed + 0.25f * leftSpeed;
    telemetry.rightSpeed = 0.75f * telemetry.rightSpeed + 0.25f * rightSpeed;
    telemetry.speed = 0.75f * telemetry.speed + 0.25f * rawSpeed;
  } else {
    telemetry.speed = 0.0f;
    telemetry.leftSpeed = 0.0f;
    telemetry.rightSpeed = 0.0f;
  }

  // 速度环PI参数刷新，积分限幅防止饱和
  speedPid.setTunings(params.speedKp, params.speedKi, 0.0f);
  speedPid.setIntegralLimit(3000.0f);
  const float speedError = params.targetSpeed - telemetry.speed;
  // 速度环输出目标倾斜角度，限幅±9度防止剧烈前倾后仰
  telemetry.speedTargetAngle = constrain(speedPid.update(speedError, dt), -9.0f, 9.0f);
}

/**
 * @brief 视觉循线逻辑更新，按摄像头读取周期刷新
 * 读取I2C摄像头线道偏移、曲率、置信度，生成转向控制量，支持自动变速
 */
void updateLineFollowing() {
#if LINE_FOLLOW_ENABLED
  const uint32_t nowMs = millis();

  // 关闭视觉时清空遥测，摄像头状态置无效
  if (!params.visionEnabled) {
    const CameraBusStatus status = Camera_GetBusStatus();
    telemetry.cameraReadOk = false;
    telemetry.cameraOk = false;
    telemetry.cameraError = CAMERA_ERROR_DISABLED;
    telemetry.cameraReceived = 0;
    telemetry.cameraOkCount = status.okCount;
    telemetry.cameraFailCount = status.failCount;
    telemetry.cameraAgeMs = status.lastOkMs == 0 ? 999999UL : nowMs - status.lastOkMs;
    telemetry.lineHeading = 0;
    telemetry.lineOffset = 0;
    telemetry.lineType = 0;
    telemetry.lineConfidence = 0;
    telemetry.lineTurn = params.targetTurn;
    return;
  }

  // 未到摄像头读取周期，直接返回
  if (nowMs - lastCameraMs < CAMERA_READ_INTERVAL_MS) {
    return;
  }
  lastCameraMs = nowMs;

  // 读取摄像头原始检测数据
  CameraDetection detection;
  const bool readOk = Camera_ReadDetection(&detection);
  const CameraBusStatus status = Camera_GetBusStatus();
  cameraDetection = detection;

  // 更新摄像头通信、识别状态遥测
  telemetry.cameraReadOk = readOk;
  telemetry.cameraOk = readOk && detection.length >= CAMERA_MIN_CONFIDENCE;
  telemetry.cameraError = status.error;
  telemetry.cameraReceived = status.received;
  telemetry.cameraOkCount = status.okCount;
  telemetry.cameraFailCount = status.failCount;
  telemetry.cameraAgeMs = status.lastOkMs == 0 ? 999999UL : nowMs - status.lastOkMs;
  telemetry.lineHeading = Camera_HeadingDeg(&detection);
  telemetry.lineOffset = Camera_Offset(&detection);
  telemetry.lineType = detection.width;
  telemetry.lineConfidence = detection.length;

  // 有效识别时，根据线条计算转向量，设置基础巡线速度
  if (telemetry.cameraOk) {
    params.targetTurn = Camera_ComputeTurn(&detection);
    params.targetSpeed = AUTO_START_LINE_SPEED;
#if LINE_FOLLOW_AUTO_SPEED
    // 自动变速：弯道越大速度越低
    if (params.visionAutoSpeed) {
      switch (detection.width) {
        case 0:
          params.targetSpeed = LINE_SPEED_STRAIGHT;
          break;
        case 1:
          params.targetSpeed = LINE_SPEED_GENTLE_CURVE;
          break;
        case 2:
          params.targetSpeed = LINE_SPEED_SHARP_CURVE;
          break;
        default:
          params.targetSpeed = LINE_SPEED_U_TURN;
          break;
      }
    }
#endif
  } else {
    // 线条丢失，转向缓慢衰减归零
    params.targetTurn *= 0.85f;
    if (fabsf(params.targetTurn) < 1.0f) {
      params.targetTurn = 0.0f;
    }
#if LINE_FOLLOW_AUTO_SPEED
    // 无线条时自动降速至0
    if (params.visionAutoSpeed) {
      params.targetSpeed = 0.0f;
    }
#endif
  }
  telemetry.lineTurn = params.targetTurn;
#endif
}

/**
 * @brief 核心直立控制循环，CONTROL_PERIOD_US高精度定时执行
 * 执行顺序：IMU姿态读取 → 速度环更新 → 倾倒保护判断 → PD平衡计算 → 转向差速合成 → 死区+渐变输出电机
 */
void updateControl() {
  const uint32_t nowUs = micros();
  // 控制周期过滤
  if (nowUs - lastControlUs < CONTROL_PERIOD_US) {
    return;
  }
  const float dt = (nowUs - lastControlUs) / 1000000.0f;
  lastControlUs = nowUs;
  const uint32_t startedUs = micros();

  // 1. IMU姿态更新，读取倾角与角速度
  telemetry.imuOk = imu.update(dt, params.axis);
  if (!telemetry.imuOk) {
    stopBalanceControl(STOP_REASON_IMU_FAIL);
    telemetry.loopUs = micros() - startedUs;
    return;
  }
  telemetry.angle = imu.angle();
  telemetry.gyroRate = imu.gyroRate();

  // 2. 同步更新速度环
  updateSpeedLoop(millis());

  // 3. 倾倒保护：倾角超出阈值直接停机
  telemetry.fallen = fabsf(telemetry.angle - params.angleOffset) > params.fallAngleLimit;
  if (telemetry.fallen) {
    stopBalanceControl(STOP_REASON_FALL);
    telemetry.loopUs = micros() - startedUs;
    return;
  }

  // 4. 未启动运行状态，保持停机
  if (!telemetry.running) {
    const uint8_t reason = telemetry.stopReason == STOP_REASON_NONE ? STOP_REASON_RUN_OFF : telemetry.stopReason;
    stopBalanceControl(reason);
    telemetry.loopUs = micros() - startedUs;
    return;
  }

  // 清除停机故障标记，正常运行
  setStopReason(STOP_REASON_NONE);

  // 5. 直立PD环计算：目标角度由速度环输出speedTargetAngle提供
  const float targetAngle = params.angleOffset + telemetry.speedTargetAngle;
  const float angleError = telemetry.angle - targetAngle;
  const float balancePwm = params.motorSign * (params.balanceKp * angleError + params.balanceKd * telemetry.gyroRate);
  telemetry.pwm = balancePwm;

  // 6. 转向P环差速计算
  const float turnPwm = params.turnKp * params.targetTurn;

  // 7. 合成左右轮原始PWM，右轮0.9机械补偿系数
  float rawLeft = balancePwm - turnPwm;
  float rawRight = (balancePwm + turnPwm) * 0.9f;

  // 全局PWM最大限幅
  rawLeft = constrain(rawLeft, -params.motorPwmLimit, params.motorPwmLimit);
  rawRight = constrain(rawRight, -params.motorPwmLimit, params.motorPwmLimit);

  // 8. 死区补偿 + 渐变滤波
  const int leftPwm = slewPwm(telemetry.leftPwm, applyDeadband(rawLeft, params.leftDeadband));
  const int rightPwm = slewPwm(telemetry.rightPwm, applyDeadband(rawRight, params.rightDeadband));

  // 9. 输出至电机驱动
  telemetry.leftPwm = leftPwm;
  telemetry.rightPwm = rightPwm;
  motors.set(leftPwm, rightPwm);

  // 记录单次控制循环耗时（调试卡顿用）
  telemetry.loopUs = micros() - startedUs;
}

/**
 * @brief 处理蓝牙下发指令：恢复默认参数、归零倾角零点、保存参数
 */
void handleCommsRequests() {
  // 恢复出厂默认参数
  if (comms.takeDefaultsRequested()) {
    stopBalanceControl(STOP_REASON_RUN_OFF);
    preferences.clear();
    params = BalanceParams();
    params.angleOffset = MECHANICAL_ZERO_ANGLE_DEG;
    speedPid.reset();
  }
  // 重置机械零点，当前倾角设为平衡零点
  if (comms.takeZeroRequested()) {
    params.angleOffset = MECHANICAL_ZERO_ANGLE_DEG;
    imu.setAngle(telemetry.angle);
    speedPid.reset();
  }
  // 保存当前全部参数到闪存
  if (comms.takeSaveRequested()) {
    saveParams();
  }
}

/**
 * @brief 串口周期打印完整遥测数据，CSV格式方便上位机绘图调试
 */
void printTelemetry() {
  // 打印周期过滤
  if (millis() - lastTelemetryMs < TELEMETRY_PERIOD_MS) {
    return;
  }
  lastTelemetryMs = millis();

  DEBUG_SERIAL.print("angle:");
  DEBUG_SERIAL.print(telemetry.angle, 2);
  DEBUG_SERIAL.print(",gyro:");
  DEBUG_SERIAL.print(telemetry.gyroRate, 2);
  DEBUG_SERIAL.print(",speed:");
  DEBUG_SERIAL.print(telemetry.speed, 1);
  DEBUG_SERIAL.print(",targetSpeed:");
  DEBUG_SERIAL.print(params.targetSpeed, 1);
  DEBUG_SERIAL.print(",targetAngle:");
  DEBUG_SERIAL.print(params.angleOffset + telemetry.speedTargetAngle, 2);
  DEBUG_SERIAL.print(",speedAngle:");
  DEBUG_SERIAL.print(telemetry.speedTargetAngle, 2);
  DEBUG_SERIAL.print(",ls:");
  DEBUG_SERIAL.print(telemetry.leftSpeed, 1);
  DEBUG_SERIAL.print(",rs:");
  DEBUG_SERIAL.print(telemetry.rightSpeed, 1);
  DEBUG_SERIAL.print(",lc:");
  DEBUG_SERIAL.print(telemetry.leftCount);
  DEBUG_SERIAL.print(",rc:");
  DEBUG_SERIAL.print(telemetry.rightCount);
  DEBUG_SERIAL.print(",pwm:");
  DEBUG_SERIAL.print(telemetry.pwm, 1);
  DEBUG_SERIAL.print(",lp:");
  DEBUG_SERIAL.print(telemetry.leftPwm);
  DEBUG_SERIAL.print(",rp:");
  DEBUG_SERIAL.print(telemetry.rightPwm);
  DEBUG_SERIAL.print(",camRead:");
  DEBUG_SERIAL.print(telemetry.cameraReadOk ? 1 : 0);
  DEBUG_SERIAL.print(",camValid:");
  DEBUG_SERIAL.print(telemetry.cameraOk ? 1 : 0);
  DEBUG_SERIAL.print(",camErr:");
  DEBUG_SERIAL.print(Camera_ErrorText(telemetry.cameraError));
  DEBUG_SERIAL.print(",camRx:");
  DEBUG_SERIAL.print(telemetry.cameraReceived);
  DEBUG_SERIAL.print(",camAge:");
  DEBUG_SERIAL.print(telemetry.cameraAgeMs);
  DEBUG_SERIAL.print(",camOkCnt:");
  DEBUG_SERIAL.print(telemetry.cameraOkCount);
  DEBUG_SERIAL.print(",camFailCnt:");
  DEBUG_SERIAL.print(telemetry.cameraFailCount);
  DEBUG_SERIAL.print(",head:");
  DEBUG_SERIAL.print(telemetry.lineHeading);
  DEBUG_SERIAL.print(",line:");
  DEBUG_SERIAL.print(telemetry.lineOffset);
  DEBUG_SERIAL.print(",type:");
  DEBUG_SERIAL.print(telemetry.lineType);
  DEBUG_SERIAL.print(",conf:");
  DEBUG_SERIAL.print(telemetry.lineConfidence);
  DEBUG_SERIAL.print(",turn:");
  DEBUG_SERIAL.print(telemetry.lineTurn, 1);
  DEBUG_SERIAL.print(",run:");
  DEBUG_SERIAL.println(telemetry.running ? 1 : 0);
}

/**
 * @brief 系统上电初始化函数，硬件初始化顺序严格分层
 * 1.调试串口 → 指示灯 → 闪存参数加载 → PID初始化 → 电机 → 编码器 → BLE → IMU → 摄像头
 */
void setup() {
  // 调试串口初始化，波特率使用工程统一宏
  DEBUG_SERIAL.begin(SERIAL_BAUDRATE);
  delay(200);

  // 状态LED引脚初始化
  if (STATUS_LED_PIN >= 0) {
    pinMode(STATUS_LED_PIN, OUTPUT);
  }

  // 读取NVS保存的参数
  loadParams();
  // 电机驱动初始化
  motors.begin();
  // 编码器中断初始化
  setupEncoders();
  // BLE蓝牙初始化，绑定参数与遥测结构体
  comms.begin(params, telemetry);

  // IMU姿态传感器初始化
  telemetry.imuOk = imu.begin();
  // I2C摄像头硬件初始化
  Camera_Init();

  // 上电自动开启循迹平衡模式（宏开关控制）
#if AUTO_START_LINE_FOLLOW
  if (telemetry.imuOk) {
    params.visionEnabled = true;
    params.visionAutoSpeed = false;
    params.targetSpeed = AUTO_START_LINE_SPEED;
    params.targetTurn = 0.0f;
    telemetry.running = true;
    telemetry.stopReason = STOP_REASON_NONE;
    speedPid.reset();
  }
#endif

  // 初始化各循环计时起点
  lastControlUs = micros();
  lastSpeedMs = millis();
  lastCameraMs = millis();
  
  // 串口打印开机日志
  DEBUG_SERIAL.println();
  DEBUG_SERIAL.print(COMMS_DEVICE_NAME);
  DEBUG_SERIAL.println(" ready");
  DEBUG_SERIAL.print("Bluetooth name: ");
  DEBUG_SERIAL.println(COMMS_BLUETOOTH_NAME);
  DEBUG_SERIAL.println("BLE UART service started");
  DEBUG_SERIAL.print("MPU6050: ");
  DEBUG_SERIAL.println(telemetry.imuOk ? "ok" : "failed");
  DEBUG_SERIAL.print("Line camera I2C: addr=0x");
  DEBUG_SERIAL.print(CAMERA_I2C_ADDRESS, HEX);
  DEBUG_SERIAL.print(", register=0x01, read every ");
  DEBUG_SERIAL.print(CAMERA_READ_INTERVAL_MS);
  DEBUG_SERIAL.println(" ms");
}

/**
 * @brief 主循环，分时调度所有任务
 * 优先级：直立控制(最高) > 视觉循线 > 蓝牙通信 > 指令处理 > 串口打印
 */
void loop() {
  updateControl();        // 核心平衡控制（高精度定时）
  updateLineFollowing();  // 视觉巡线更新
  comms.handle();         // 蓝牙接收、数据上报
  handleCommsRequests();  // 蓝牙指令处理
  printTelemetry();       // 调试串口遥测输出
}