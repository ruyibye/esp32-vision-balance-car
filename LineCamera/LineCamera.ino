/**
 * @file LineCamera.ino
 * @brief 摄像头循线系统主程序入口
 * 
 * ESP32-S3-EYE 开发板上的摄像头循线主程序。
 * 
 * 系统架构：三个FreeRTOS任务通过队列串联
 *   摄像头采集任务 → xQueueAIFrame → 循线检测任务 → xQueueIICData → I2C从机发送任务
 * 
 * 最终通过I2C从机（地址0x52，寄存器0x01）向外输出4字节循线结果，
 * 供平衡车主控MCU读取。
 */

#include "camera_setting.h"      // 摄像头初始化模块
#include "iic_data_send.hpp"    // I2C从机数据发送模块
#include "line_detection.hpp"   // 循线检测算法模块

// 帧队列：摄像头采集任务 → 循线检测任务（容量2帧，camera_fb_t* 指针）
static QueueHandle_t xQueueAIFrame = NULL;
// 结果队列：循线检测任务 → I2C发送任务（容量1，覆盖式写入）
static QueueHandle_t xQueueIICData = NULL;

/**
 * @brief 系统初始化（Arduino setup，只执行一次）
 * 
 * 1. 初始化串口（115200波特率）用于调试输出
 * 2. 创建两个FreeRTOS队列用于任务间通信
 * 3. 依次注册三个模块（摄像头、循线检测、I2C发送）
 * 4. 打印就绪信息和I2C从机地址
 */
void setup() {
  // 初始化串口，波特率115200
  Serial.begin(115200);
  delay(1000);  // 等待串口稳定
  Serial.println();
  Serial.println("LineCamera serial test");

  // 创建帧队列：2个槽位，每个存一个摄像头帧缓冲指针
  xQueueAIFrame = xQueueCreate(2, sizeof(camera_fb_t *));
  // 创建结果队列：1个槽位，存循线检测结果结构体（覆盖式写入）
  xQueueIICData = xQueueCreate(1, sizeof(iic_send_data_t));

  // 注册摄像头模块：RGB565格式，240x240分辨率，2帧缓冲，输出到xQueueAIFrame
  register_camera(PIXFORMAT_RGB565, FRAMESIZE_240X240, 2, xQueueAIFrame);
  // 注册循线检测模块：输入帧队列，输出结果队列，处理完归还帧缓冲
  register_line_detection(xQueueAIFrame, xQueueIICData, true);
  // 注册I2C从机发送模块：输入结果队列，无输出
  register_iic_data_send(xQueueIICData, NULL);

  Serial.println("LineCamera ready");
  Serial.println("I2C slave address: 0x52, register: 0x01");
}

/**
 * @brief 主循环（Arduino loop）
 * 
 * 所有业务逻辑都在FreeRTOS独立任务中运行，
 * 主循环保持空闲，无需额外操作。
 */
void loop() {
  
}
