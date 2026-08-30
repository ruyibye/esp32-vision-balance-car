/**
 * @file iic_data_send.hpp
 * @brief I2C从机数据发送模块头文件
 * 
 * 本模块将循线检测结果通过I2C总线发送给主控MCU。
 * ESP32作为I2C从机设备，地址0x52，主控读取寄存器0x01可获取4字节检测数据。
 * 数据通过FreeRTOS队列从循线任务接收，缓存在本地供I2C读取。
 */

#pragma once

// FreeRTOS相关头文件
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

/**
 * @brief I2C发送数据结构体
 * 
 * 4字节数据包，通过I2C寄存器0x01对外提供。
 * 含义由循线检测模块定义：
 *   center_x         - 航向角（heading），单位：度，有符号
 *   center_y         - 横向偏移量 + 128（偏移量以128为中心值）
 *   detection_width  - 赛道类型（0~3）
 *   detection_length - 检测置信度（0~100）
 */
typedef struct
{
  uint8_t center_x;          // 航向角（int8度，存为uint8）
  uint8_t center_y;          // 横向偏移 + 128基准
  uint8_t detection_width;   // 赛道类型编码
  uint8_t detection_length;  // 置信度 0~100
}iic_send_data_t;

/**
 * @brief 注册并启动I2C从机数据发送任务
 * 
 * @param result_i  输入队列：接收循线检测结果（iic_send_data_t）
 * @param result_o  输出队列（当前未使用，预留扩展）
 */
void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o);
