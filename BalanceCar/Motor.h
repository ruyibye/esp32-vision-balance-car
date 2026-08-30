/**
 * @file Motor.h
 * @brief TB6612电机驱动类头文件
 * 
 * 双路直流电机PWM驱动，兼容ESP Arduino v2和v3版本的LEDC API差异。
 * 支持正反转、停止、死区补偿、PWM限幅。
 */

#ifndef MOTOR_H
#define MOTOR_H

#include "Config.h"

/**
 * @class MotorDriver
 * @brief TB6612双路电机驱动类
 * 
 * 通过GPIO控制方向引脚（AIN1/AIN2、BIN1/BIN2），
 * 通过LEDC PWM控制速度，STBY引脚控制驱动芯片待机/工作。
 */
class MotorDriver {
 public:
  /** @brief 初始化电机驱动引脚和PWM */
  void begin();

  /**
   * @brief 设置左右电机PWM值
   * @param leftPwm 左轮PWM（正值正转，负值反转，0停止）
   * @param rightPwm 右轮PWM
   */
  void set(int leftPwm, int rightPwm);

  /** @brief 紧急停止：PWM清零，STBY拉低进入待机 */
  void stop();

  /** @brief 获取PWM最大占空比值 */
  int maxDuty() const;

 private:
  /**
   * @brief 单路电机控制内部函数
   * @param pwm PWM值（带符号）
   * @param in1 方向引脚1
   * @param in2 方向引脚2
   * @param pwmPin PWM输出引脚
   * @param channel LEDC通道号
   * @param invert 是否反转方向
   */
  void writeOne(int pwm, int in1, int in2, int pwmPin, int channel, bool invert);

  /**
   * @brief 写入PWM占空比（兼容v2/v3 API差异）
   * @param pwmPin PWM引脚（v3用）
   * @param channel 通道号（v2用）
   * @param duty 占空比值
   */
  void writePwm(int pwmPin, int channel, int duty);
};

#endif
