/**
 * @file PID.h
 * @brief PID控制器类头文件
 * 
 * 通用增量式PID控制器，支持比例、积分、微分三项独立调节，
 * 积分限幅防止饱和，首次更新跳过微分项避免冲击。
 */

#ifndef PID_H
#define PID_H

#include <Arduino.h>

/**
 * @class PIDController
 * @brief PID控制器类
 * 
 * 经典PID控制算法：输出 = Kp*误差 + Ki*积分 + Kd*微分
 * 积分项带限幅保护，防止积分饱和导致超调。
 */
class PIDController {
 public:
  /** @brief 默认构造函数，参数全部为0 */
  PIDController() = default;
  
  /**
   * @brief 带参数构造函数
   * @param kp 比例系数
   * @param ki 积分系数
   * @param kd 微分系数
   */
  PIDController(float kp, float ki, float kd);

  /**
   * @brief 设置PID三个参数
   * @param kp 比例系数
   * @param ki 积分系数
   * @param kd 微分系数
   */
  void setTunings(float kp, float ki, float kd);

  /**
   * @brief 设置积分限幅值
   * @param limit 积分累加的最大绝对值
   */
  void setIntegralLimit(float limit);

  /** @brief 重置控制器：清零积分、清除历史误差 */
  void reset();

  /**
   * @brief 更新PID计算
   * @param error 当前误差值（目标值 - 反馈值）
   * @param dt 采样时间间隔（秒）
   * @return PID输出值
   */
  float update(float error, float dt);

 private:
  float kp_ = 0.0f;          // 比例系数
  float ki_ = 0.0f;          // 积分系数
  float kd_ = 0.0f;          // 微分系数
  float integral_ = 0.0f;    // 积分累加值
  float lastError_ = 0.0f;   // 上一次误差值（用于计算微分）
  float integralLimit_ = 1000.0f;  // 积分限幅
  bool firstUpdate_ = true;  // 首次更新标志（首次跳过微分项）
};

#endif
