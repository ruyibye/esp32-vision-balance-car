/**
 * @file Camera.h
 * @brief 视觉循线摄像头I2C读取模块头文件
 * 
 * 主控ESP32-S3通过I2C总线读取摄像头循线模块（从机地址0x52）的检测结果。
 * 通信协议：先写寄存器地址0x01，再读4字节数据。
 * 
 * 4字节数据格式：
 *   centerX : 航向角（int8_t，-90~+90度，右偏为正）
 *   centerY : 横向偏移（128=中心，<128偏左，>128偏右）
 *   width   : 赛道类型（0直行/1缓弯/2急弯/3掉头）
 *   length  : 检测置信度（0~100）
 */

#ifndef CAMERA_H
#define CAMERA_H

#include <Arduino.h>
#include <Wire.h>
#include "Config.h"

/**
 * @brief 摄像头检测结果结构体（4字节，与I2C从机输出一一对应）
 */
typedef struct {
  uint8_t centerX;   // 航向角（int8编码，右偏为正）
  uint8_t centerY;   // 横向偏移（128为中心基准）
  uint8_t width;     // 赛道类型编码（0~3）
  uint8_t length;    // 置信度（0~100）
} CameraDetection;

// 错误码定义（防止重复定义）
#ifndef CAMERA_ERROR_OK
#define CAMERA_ERROR_OK 0                    // 读取成功
#define CAMERA_ERROR_NOT_INITIALIZED 240     // 未初始化
#define CAMERA_ERROR_BAD_ARGUMENT 241        // 参数错误
#define CAMERA_ERROR_RX_SHORT 242            // 接收字节数不足
#define CAMERA_ERROR_DISABLED 243            // 功能禁用
#endif

/**
 * @brief I2C总线状态结构体
 * 
 * 统计通信成功率、错误码、上次成功时间等，用于诊断和遥测。
 */
typedef struct {
  bool initialized;       // 是否已初始化
  bool readOk;            // 上次读取是否成功
  uint8_t error;          // 上次错误码
  uint8_t received;       // 上次实际接收字节数
  uint8_t expected;       // 期望接收字节数（=4）
  uint32_t okCount;       // 累计成功次数
  uint32_t failCount;     // 累计失败次数
  uint32_t lastOkMs;      // 上次成功读取的时间戳
} CameraBusStatus;

/** @brief 初始化I2C总线和摄像头模块 */
bool Camera_Init(void);

/**
 * @brief 读取一次摄像头检测结果
 * @param result 输出参数，存放读取到的4字节数据
 * @return true=读取成功，false=失败（result中填充上次有效值但置信度清零）
 */
bool Camera_ReadDetection(CameraDetection *result);

/** @brief 串口打印检测结果（调试用） */
void Camera_PrintResult(const CameraDetection *result);

/** @brief 获取I2C总线状态统计 */
CameraBusStatus Camera_GetBusStatus(void);

/** @brief 错误码转文字描述 */
const char *Camera_ErrorText(uint8_t error);

/**
 * @brief 航向角转换：centerX原始字节 → int8角度值
 * @return 航向角（度），右偏为正
 */
int8_t Camera_HeadingDeg(const CameraDetection *result);

/**
 * @brief 横向偏移转换：centerY - 128
 * @return 偏移量（像素），正=偏右，负=偏左
 */
int Camera_Offset(const CameraDetection *result);

/**
 * @brief 根据检测结果计算转向量
 * 
 * 转向量 = 转向符号 × (中心Kp×偏移 + 航向Kp×航向角) × 弯道增益
 * 结果限幅在 ±LINE_FOLLOW_TURN_MAX 范围内。
 * 
 * @return 转向量（PWM单位），置信度不足时返回0
 */
float Camera_ComputeTurn(const CameraDetection *result);

#endif
