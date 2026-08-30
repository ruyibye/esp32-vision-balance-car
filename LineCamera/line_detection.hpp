/**
 * @file line_detection.hpp
 * @brief 循线检测模块头文件
 * 
 * 提供摄像头循线检测的注册接口。
 * 输入：摄像头帧队列（RGB565格式）
 * 输出：循线检测结果队列（航向角、偏移量、赛道类型、置信度）
 */

#pragma once

// ESP摄像头驱动头文件
#include "esp_camera.h"
// FreeRTOS相关头文件
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
// I2C发送数据结构体定义
#include "iic_data_send.hpp"

/**
 * @brief 注册并启动循线检测任务
 * 
 * 创建独立任务持续从输入队列获取摄像头帧，
 * 运行黑色赛道带检测算法，将结果写入输出队列。
 * 
 * @param frame_i          输入队列句柄（camera_fb_t* 类型的帧指针）
 * @param result_o         输出队列句柄（iic_send_data_t 检测结果）
 * @param camera_fb_return 处理完后是否将帧缓冲区归还给摄像头驱动
 */
void register_line_detection(const QueueHandle_t frame_i,
                             const QueueHandle_t result_o,
                             const bool camera_fb_return);
