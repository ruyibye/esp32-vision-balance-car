/**
 * @file MPU6050.h
 * @brief MPU6050六轴陀螺仪封装类头文件
 * 
 * 基于I2Cdev/MPU6050库的二次封装，提供：
 * - 陀螺仪零偏校准（500次采样平均）
 * - 加速度计+陀螺仪互补滤波融合角度（系数0.98/0.02）
 * - 支持X轴或Y轴平衡选择
 */

#ifndef BALANCE_MPU6050_H
#define BALANCE_MPU6050_H

#include "Config.h"
#include "src/MPU6050/I2Cdev.h"
#include "src/MPU6050/MPU6050.h"

/**
 * @class BalanceMPU6050
 * @brief MPU6050六轴传感器封装类
 * 
 * 读取加速度计和陀螺仪原始数据，通过互补滤波融合得到稳定的倾角。
 * 陀螺仪量程±250°/s，加速度计量程±2g。
 */
class BalanceMPU6050 {
 public:
  /**
   * @brief 构造函数
   * @param address I2C设备地址，默认0x68（AD0接GND）
   */
  explicit BalanceMPU6050(uint8_t address = MPU6050_ADDRESS);

  /**
   * @brief 初始化传感器
   * @return true=初始化成功且连接正常，false=失败
   * 
   * 初始化I2C总线、设置量程、测试连接、校准陀螺仪零偏。
   */
  bool begin();

  /**
   * @brief 更新传感器数据并计算融合角度
   * @param dt 采样间隔（秒）
   * @param axis 平衡轴选择：0=X轴，1=Y轴
   * @return true=更新成功，false=传感器异常
   */
  bool update(float dt, int axis);

  /** @brief 传感器是否正常工作 */
  bool ok() const;

  /** @brief 获取当前融合角度（度） */
  float angle() const;

  /** @brief 获取当前角速度（度/秒），已扣除零偏 */
  float gyroRate() const;

  /**
   * @brief 手动设置当前角度
   * @param angleDeg 角度值（度）
   * 
   * 用于零点校准或重置角度参考。
   */
  void setAngle(float angleDeg);

 private:
  /** @brief 陀螺仪零偏校准：静止状态下采样500次取平均 */
  void calibrateGyro();

  ::MPU6050 sensor_;       // MPU6050底层传感器对象
  bool ok_ = false;        // 传感器连接状态标志
  float angle_ = 0.0f;     // 互补滤波融合后的角度（度）
  float gyroRate_ = 0.0f;  // 角速度（度/秒），已扣除零偏
  float gyroBiasX_ = 0.0f; // X轴陀螺仪零偏
  float gyroBiasY_ = 0.0f; // Y轴陀螺仪零偏
};

#endif
