/**
 * @file PID.cpp
 * @brief PID控制器实现
 * 
 * 经典位置式PID算法实现，包含积分限幅、首次更新跳过微分等保护机制。
 */

#include "PID.h"

/**
 * @brief 带参数构造函数，直接调用setTunings设置参数
 */
PIDController::PIDController(float kp, float ki, float kd) {
  setTunings(kp, ki, kd);
}

/**
 * @brief 设置PID三个参数
 * @param kp 比例系数
 * @param ki 积分系数
 * @param kd 微分系数
 */
void PIDController::setTunings(float kp, float ki, float kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

/**
 * @brief 设置积分限幅（取绝对值）
 * @param limit 积分累加的最大绝对值
 */
void PIDController::setIntegralLimit(float limit) {
  integralLimit_ = fabsf(limit);
}

/**
 * @brief 重置控制器状态
 * 
 * 清零积分项、清除上次误差记录、重置首次更新标志。
 * 切换控制模式或重新启动时调用，避免历史值干扰。
 */
void PIDController::reset() {
  integral_ = 0.0f;
  lastError_ = 0.0f;
  firstUpdate_ = true;
}

/**
 * @brief PID计算核心函数
 * 
 * 输出 = Kp * error + Ki * integral + Kd * derivative
 * 
 * @param error 当前误差
 * @param dt 采样时间间隔（秒），必须>0且为有限值
 * @return PID输出值；dt无效时只返回比例项
 */
float PIDController::update(float error, float dt) {
  // dt无效（<=0或非有限值）时，只返回比例项，不更新积分和微分
  if (dt <= 0.0f || !isfinite(dt)) {
    return kp_ * error;
  }

  // 积分项：误差对时间的累加
  integral_ += error * dt;
  // 积分限幅：防止积分饱和（误差长时间存在导致积分过大，超调严重）
  integral_ = constrain(integral_, -integralLimit_, integralLimit_);

  // 微分项：误差的变化率
  float derivative = 0.0f;
  if (!firstUpdate_) {
    // 非首次更新：用(当前误差-上次误差)/dt计算微分
    derivative = (error - lastError_) / dt;
  }
  firstUpdate_ = false;  // 首次之后都有微分
  lastError_ = error;    // 保存当前误差供下次使用

  // PID三项求和输出
  return kp_ * error + ki_ * integral_ + kd_ * derivative;
}
