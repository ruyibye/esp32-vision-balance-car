/**
 * @file Motor.cpp
 * @brief TB6612电机驱动实现
 * 
 * 双路H桥电机驱动，通过GPIO控制方向，LEDC输出PWM控制速度。
 * 兼容ESP Arduino v2（通道号寻址）和v3（引脚号寻址）两种API。
 */

#include "Motor.h"

/**
 * @brief 初始化电机驱动
 * 
 * 配置STBY、方向引脚为输出模式，配置两路LEDC PWM通道，
 * 最后调用stop()确保上电时电机静止。
 */
void MotorDriver::begin() {
  // 配置控制引脚为输出模式
  pinMode(MOTOR_STBY, OUTPUT);
  pinMode(MOTOR_L_AIN1, OUTPUT);
  pinMode(MOTOR_L_AIN2, OUTPUT);
  pinMode(MOTOR_R_BIN1, OUTPUT);
  pinMode(MOTOR_R_BIN2, OUTPUT);

  // 配置PWM：ESP Arduino v3用引脚号，v2用通道号
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(MOTOR_L_PWM, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcAttach(MOTOR_R_PWM, PWM_FREQUENCY, PWM_RESOLUTION);
#else
  ledcSetup(0, PWM_FREQUENCY, PWM_RESOLUTION);  // 通道0：左电机
  ledcSetup(1, PWM_FREQUENCY, PWM_RESOLUTION);  // 通道1：右电机
  ledcAttachPin(MOTOR_L_PWM, 0);
  ledcAttachPin(MOTOR_R_PWM, 1);
#endif

  stop();  // 初始状态：电机停止
}

/**
 * @brief 设置左右电机PWM
 * @param leftPwm 左轮PWM（带符号，范围 -maxDuty ~ +maxDuty）
 * @param rightPwm 右轮PWM
 * 
 * 先限幅，再拉高STBY使能驱动芯片，最后分别写入两路电机。
 */
void MotorDriver::set(int leftPwm, int rightPwm) {
  // PWM限幅，防止超出硬件范围
  leftPwm = constrain(leftPwm, -maxDuty(), maxDuty());
  rightPwm = constrain(rightPwm, -maxDuty(), maxDuty());

  digitalWrite(MOTOR_STBY, HIGH);  // 退出待机模式，驱动芯片工作

  // 分别写入左右电机
  writeOne(leftPwm, MOTOR_L_AIN1, MOTOR_L_AIN2, MOTOR_L_PWM, 0, MOTOR_L_INVERT);
  writeOne(rightPwm, MOTOR_R_BIN1, MOTOR_R_BIN2, MOTOR_R_PWM, 1, MOTOR_R_INVERT);
}

/**
 * @brief 紧急停止电机
 * 
 * 两路PWM清零，STBY拉低进入待机模式，驱动芯片输出高阻态，
 * 电机自由滑行（非刹车）。
 */
void MotorDriver::stop() {
  writeOne(0, MOTOR_L_AIN1, MOTOR_L_AIN2, MOTOR_L_PWM, 0, false);
  writeOne(0, MOTOR_R_BIN1, MOTOR_R_BIN2, MOTOR_R_PWM, 1, false);
  digitalWrite(MOTOR_STBY, LOW);  // 进入待机，省电+安全
}

/** @brief 返回PWM最大占空比值（由分辨率决定，10位=1023） */
int MotorDriver::maxDuty() const {
  return PWM_MAX_DUTY;
}

/**
 * @brief 单路电机控制（内部函数）
 * 
 * 根据PWM符号设置方向引脚IN1/IN2电平：
 *   PWM > 0：IN1=HIGH, IN2=LOW  → 正转
 *   PWM < 0：IN1=LOW,  IN2=HIGH → 反转
 *   PWM = 0：IN1=LOW,  IN2=LOW  → 滑行（高阻）
 * 
 * @param pwm PWM值（带符号）
 * @param in1 方向引脚1
 * @param in2 方向引脚2
 * @param pwmPin PWM引脚
 * @param channel LEDC通道号
 * @param invert 是否反转方向逻辑
 */
void MotorDriver::writeOne(int pwm, int in1, int in2, int pwmPin, int channel, bool invert) {
  // 方向反转处理
  if (invert) {
    pwm = -pwm;
  }

  // 取绝对值作为占空比
  const int duty = constrain(abs(pwm), 0, maxDuty());

  // 占空比为0时，双低电平 → 电机自由滑行
  if (duty == 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    writePwm(pwmPin, channel, 0);
    return;
  }

  // 正反转方向设置
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm > 0 ? LOW : HIGH);
  writePwm(pwmPin, channel, duty);
}

/**
 * @brief 写入PWM占空比（兼容v2/v3 API）
 * 
 * ESP Arduino v3：ledcWrite(pin, duty)  用引脚号寻址
 * ESP Arduino v2：ledcWrite(channel, duty)  用通道号寻址
 */
void MotorDriver::writePwm(int pwmPin, int channel, int duty) {
  duty = constrain(duty, 0, maxDuty());
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pwmPin, duty);
#else
  ledcWrite(channel, duty);
#endif
}
