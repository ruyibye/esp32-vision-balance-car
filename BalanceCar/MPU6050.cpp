/**
 * @file MPU6050.cpp
 * @brief MPU6050六轴陀螺仪实现
 * 
 * 互补滤波角度融合：
 *   angle = 0.98 * (angle + gyro * dt) + 0.02 * accelAngle
 * 
 * 陀螺仪负责高频动态响应，加速度计负责低频绝对角度参考，
 * 两者互补消除各自缺点（陀螺漂移、加速度噪声）。
 */

#include "MPU6050.h"

/**
 * @brief 构造函数，初始化底层MPU6050对象
 */
BalanceMPU6050::BalanceMPU6050(uint8_t address) : sensor_(address) {
}

/**
 * @brief 初始化MPU6050传感器
 * 
 * 流程：
 * 1. 初始化I2C总线（引脚、时钟、超时）
 * 2. 唤醒传感器、设置量程
 *    - 陀螺仪：±250°/s（灵敏度131 LSB/(°/s)）
 *    - 加速度计：±2g
 * 3. 测试连接（读取WHO_AM_I寄存器）
 * 4. 连接成功则校准陀螺仪零偏
 * 
 * @return true=成功，false=连接失败
 */
bool BalanceMPU6050::begin() {
  // 初始化I2C总线
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_FREQUENCY);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  // 初始化传感器（唤醒、复位等）
  sensor_.initialize();
  // 设置陀螺仪满量程 ±250°/s
  sensor_.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  // 设置加速度计满量程 ±2g
  sensor_.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);

  // 测试传感器连接（读取WHO_AM_I寄存器）
  ok_ = sensor_.testConnection();
  if (ok_) {
    calibrateGyro();  // 连接成功则校准零偏
  }
  return ok_;
}

/**
 * @brief 更新传感器读数并计算融合角度
 * 
 * 读取6轴原始数据 → 计算加速度角度和角速度 → 互补滤波融合
 * 
 * @param dt 采样时间间隔（秒）
 * @param axis 平衡轴：0=X轴（俯仰），1=Y轴（横滚）
 * @return true=更新成功，false=数据无效
 */
bool BalanceMPU6050::update(float dt, int axis) {
  if (!ok_) {
    return false;
  }

  // 读取6轴原始数据：ax,ay,az 加速度；gx,gy,gz 陀螺仪
  int16_t ax, ay, az, gx, gy, gz;
  sensor_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // 根据选择的轴计算角度和角速度
  float accelAngle = 0.0f;
  if (axis == 0) {
    // X轴平衡：用ay/az计算俯仰角，gx为俯仰角速度
    accelAngle = atan2f((float)ay, (float)az) * RAD_TO_DEG;
    gyroRate_ = ((float)gx - gyroBiasX_) / 131.0f;  // ÷131转为度/秒
  } else {
    // Y轴平衡：用-ax/az计算横滚角，gy为横滚角速度
    accelAngle = atan2f(-(float)ax, (float)az) * RAD_TO_DEG;
    gyroRate_ = ((float)gy - gyroBiasY_) / 131.0f;
  }

  // 数据有效性检查：非有限值或dt无效则返回失败
  if (!isfinite(accelAngle) || !isfinite(gyroRate_) || dt <= 0.0f) {
    return false;
  }

  // 互补滤波融合角度：0.98权重给陀螺仪（动态），0.02给加速度计（静态）
  angle_ = 0.98f * (angle_ + gyroRate_ * dt) + 0.02f * accelAngle;
  return true;
}

/** @brief 返回传感器连接状态 */
bool BalanceMPU6050::ok() const {
  return ok_;
}

/** @brief 返回当前融合角度（度） */
float BalanceMPU6050::angle() const {
  return angle_;
}

/** @brief 返回当前角速度（度/秒） */
float BalanceMPU6050::gyroRate() const {
  return gyroRate_;
}

/**
 * @brief 手动设置角度值
 * 
 * 用于零点校准或机械零点对齐，直接覆盖融合角度值。
 */
void BalanceMPU6050::setAngle(float angleDeg) {
  angle_ = angleDeg;
}

/**
 * @brief 陀螺仪零偏校准
 * 
 * 静止状态下采样500次陀螺仪数据取平均，作为零偏值。
 * 校准期间设备必须保持完全静止，否则会引入系统误差。
 * 每次采样间隔2ms，总耗时约1秒。
 */
void BalanceMPU6050::calibrateGyro() {
  constexpr int samples = 500;  // 采样次数
  int16_t ax, ay, az, gx, gy, gz;
  long sumX = 0;  // X轴累加和
  long sumY = 0;  // Y轴累加和

  for (int i = 0; i < samples; ++i) {
    sensor_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sumX += gx;
    sumY += gy;
    delay(2);  // 采样间隔
  }

  // 计算平均零偏
  gyroBiasX_ = (float)sumX / samples;
  gyroBiasY_ = (float)sumY / samples;
}
