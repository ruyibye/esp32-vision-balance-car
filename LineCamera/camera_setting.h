/**
 * @file camera_setting.h
 * @brief ESP32摄像头引脚配置与初始化接口头文件
 * 
 * 本文件定义了多种ESP32摄像头开发板的GPIO引脚映射宏，
 * 并提供摄像头初始化函数的C语言接口声明。
 * 通过条件编译选择对应开发板的引脚配置。
 * 当前默认使用 ESP32S3_EYE 开发板。
 */

#pragma once

// FreeRTOS相关头文件（队列、任务、信号量）
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ESP官方摄像头驱动头文件
#include "esp_camera.h"

// —— 当前使用的摄像头模组型号 ——
// 定义此宏将启用ESP32S3_EYE对应的引脚配置分支
#define CAMERA_MODEL_ESP32S3_EYE

// ============================================================================
// 以下为各款摄像头开发板的GPIO引脚宏定义，通过条件编译选择其一
// 引脚含义说明：
//   PWDN  - 掉电控制（Power Down）
//   RESET - 硬件复位
//   XCLK  - 外部时钟输出（给传感器提供主时钟）
//   SIOD  - SCCB数据线（I2C SDA）
//   SIOC  - SCCB时钟线（I2C SCL）
//   Y2~Y9 - 8位并行图像数据（D0~D7）
//   VSYNC - 垂直同步信号（帧同步）
//   HREF  - 水平参考信号（行同步）
//   PCLK  - 像素时钟
//   LED   - 板载LED/补光灯
// ============================================================================

#if defined(CAMERA_MODEL_WROVER_KIT)
// WROVER-KIT开发板引脚配置
#define PWDN_GPIO_NUM    -1
#define RESET_GPIO_NUM   -1
#define XCLK_GPIO_NUM    21
#define SIOD_GPIO_NUM    26
#define SIOC_GPIO_NUM    27
#define Y9_GPIO_NUM      35
#define Y8_GPIO_NUM      34
#define Y7_GPIO_NUM      39
#define Y6_GPIO_NUM      36
#define Y5_GPIO_NUM      19
#define Y4_GPIO_NUM      18
#define Y3_GPIO_NUM       5
#define Y2_GPIO_NUM       4
#define VSYNC_GPIO_NUM   25
#define HREF_GPIO_NUM    23
#define PCLK_GPIO_NUM    22

#elif defined(CAMERA_MODEL_ESP_EYE)
// ESP-EYE开发板引脚配置
#define PWDN_GPIO_NUM    -1
#define RESET_GPIO_NUM   -1
#define XCLK_GPIO_NUM    4
#define SIOD_GPIO_NUM    18
#define SIOC_GPIO_NUM    23
#define Y9_GPIO_NUM      36
#define Y8_GPIO_NUM      37
#define Y7_GPIO_NUM      38
#define Y6_GPIO_NUM      39
#define Y5_GPIO_NUM      35
#define Y4_GPIO_NUM      14
#define Y3_GPIO_NUM      13
#define Y2_GPIO_NUM      34
#define VSYNC_GPIO_NUM   5
#define HREF_GPIO_NUM    27
#define PCLK_GPIO_NUM    25
#define LED_GPIO_NUM     22

#elif defined(CAMERA_MODEL_M5STACK_PSRAM)
// M5Stack PSRAM版摄像头引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    15
#define XCLK_GPIO_NUM     27
#define SIOD_GPIO_NUM     25
#define SIOC_GPIO_NUM     23
#define Y9_GPIO_NUM       19
#define Y8_GPIO_NUM       36
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       39
#define Y5_GPIO_NUM        5
#define Y4_GPIO_NUM       34
#define Y3_GPIO_NUM       35
#define Y2_GPIO_NUM       32
#define VSYNC_GPIO_NUM    22
#define HREF_GPIO_NUM     26
#define PCLK_GPIO_NUM     21

#elif defined(CAMERA_MODEL_M5STACK_V2_PSRAM)
// M5Stack V2 PSRAM版引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    15
#define XCLK_GPIO_NUM     27
#define SIOD_GPIO_NUM     22
#define SIOC_GPIO_NUM     23
#define Y9_GPIO_NUM       19
#define Y8_GPIO_NUM       36
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       39
#define Y5_GPIO_NUM        5
#define Y4_GPIO_NUM       34
#define Y3_GPIO_NUM       35
#define Y2_GPIO_NUM       32
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     26
#define PCLK_GPIO_NUM     21

#elif defined(CAMERA_MODEL_M5STACK_WIDE)
// M5Stack广角摄像头引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    15
#define XCLK_GPIO_NUM     27
#define SIOD_GPIO_NUM     22
#define SIOC_GPIO_NUM     23
#define Y9_GPIO_NUM       19
#define Y8_GPIO_NUM       36
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       39
#define Y5_GPIO_NUM        5
#define Y4_GPIO_NUM       34
#define Y3_GPIO_NUM       35
#define Y2_GPIO_NUM       32
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     26
#define PCLK_GPIO_NUM     21
#define LED_GPIO_NUM       2

#elif defined(CAMERA_MODEL_M5STACK_ESP32CAM)
// M5Stack ESP32-CAM引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    15
#define XCLK_GPIO_NUM     27
#define SIOD_GPIO_NUM     25
#define SIOC_GPIO_NUM     23
#define Y9_GPIO_NUM       19
#define Y8_GPIO_NUM       36
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       39
#define Y5_GPIO_NUM        5
#define Y4_GPIO_NUM       34
#define Y3_GPIO_NUM       35
#define Y2_GPIO_NUM       17
#define VSYNC_GPIO_NUM    22
#define HREF_GPIO_NUM     26
#define PCLK_GPIO_NUM     21

#elif defined(CAMERA_MODEL_M5STACK_UNITCAM)
// M5Stack UnitCam引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    15
#define XCLK_GPIO_NUM     27
#define SIOD_GPIO_NUM     25
#define SIOC_GPIO_NUM     23
#define Y9_GPIO_NUM       19
#define Y8_GPIO_NUM       36
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       39
#define Y5_GPIO_NUM        5
#define Y4_GPIO_NUM       34
#define Y3_GPIO_NUM       35
#define Y2_GPIO_NUM       32
#define VSYNC_GPIO_NUM    22
#define HREF_GPIO_NUM     26
#define PCLK_GPIO_NUM     21

#elif defined(CAMERA_MODEL_AI_THINKER)
// 安信可（AI-Thinker）ESP32-CAM引脚配置（最常用的第三方模组）
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22
// 闪光灯LED引脚：4为闪光灯，33为普通LED
#define LED_GPIO_NUM       4

#elif defined(CAMERA_MODEL_TTGO_T_JOURNAL)
// TTGO T-Journal摄像头引脚配置
#define PWDN_GPIO_NUM      0
#define RESET_GPIO_NUM    15
#define XCLK_GPIO_NUM     27
#define SIOD_GPIO_NUM     25
#define SIOC_GPIO_NUM     23
#define Y9_GPIO_NUM       19
#define Y8_GPIO_NUM       36
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       39
#define Y5_GPIO_NUM        5
#define Y4_GPIO_NUM       34
#define Y3_GPIO_NUM       35
#define Y2_GPIO_NUM       17
#define VSYNC_GPIO_NUM    22
#define HREF_GPIO_NUM     26
#define PCLK_GPIO_NUM     21

#elif defined(CAMERA_MODEL_XIAO_ESP32S3)
// Seeed XIAO ESP32S3摄像头引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

#elif defined(CAMERA_MODEL_ESP32_CAM_BOARD)
// ESP32-CAM-Board开发板引脚配置
// 注意：板上18针排座的Y5和Y3引脚是互换的
#define USE_BOARD_HEADER 0   // 0=使用板载摄像头，1=使用排座外接
#define PWDN_GPIO_NUM    32
#define RESET_GPIO_NUM   33
#define XCLK_GPIO_NUM     4
#define SIOD_GPIO_NUM    18
#define SIOC_GPIO_NUM    23
#define Y9_GPIO_NUM      36
#define Y8_GPIO_NUM      19
#define Y7_GPIO_NUM      21
#define Y6_GPIO_NUM      39
#if USE_BOARD_HEADER
#define Y5_GPIO_NUM      13  // 排座模式
#else
#define Y5_GPIO_NUM      35  // 板载模式
#endif
#define Y4_GPIO_NUM      14
#if USE_BOARD_HEADER
#define Y3_GPIO_NUM      35  // 排座模式（与Y5互换）
#else
#define Y3_GPIO_NUM      13  // 板载模式
#endif
#define Y2_GPIO_NUM      34
#define VSYNC_GPIO_NUM    5
#define HREF_GPIO_NUM    27
#define PCLK_GPIO_NUM    25

#elif defined(CAMERA_MODEL_ESP32S3_CAM_LCD)
// ESP32S3-CAM-LCD带屏开发板引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     40
#define SIOD_GPIO_NUM     17
#define SIOC_GPIO_NUM     18
#define Y9_GPIO_NUM       39
#define Y8_GPIO_NUM       41
#define Y7_GPIO_NUM       42
#define Y6_GPIO_NUM       12
#define Y5_GPIO_NUM       3
#define Y4_GPIO_NUM       14
#define Y3_GPIO_NUM       47
#define Y2_GPIO_NUM       13
#define VSYNC_GPIO_NUM    21
#define HREF_GPIO_NUM     38
#define PCLK_GPIO_NUM     11

#elif defined(CAMERA_MODEL_ESP32S2_CAM_BOARD)
// ESP32S2-CAM-Board开发板引脚配置
#define USE_BOARD_HEADER 0
#define PWDN_GPIO_NUM     1
#define RESET_GPIO_NUM    2
#define XCLK_GPIO_NUM     42
#define SIOD_GPIO_NUM     41
#define SIOC_GPIO_NUM     18
#define Y9_GPIO_NUM       16
#define Y8_GPIO_NUM       39
#define Y7_GPIO_NUM       40
#define Y6_GPIO_NUM       15
#if USE_BOARD_HEADER
#define Y5_GPIO_NUM       12
#else
#define Y5_GPIO_NUM       13
#endif
#define Y4_GPIO_NUM       5
#if USE_BOARD_HEADER
#define Y3_GPIO_NUM       13
#else
#define Y3_GPIO_NUM       12
#endif
#define Y2_GPIO_NUM       14
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     4
#define PCLK_GPIO_NUM     3

#elif defined(CAMERA_MODEL_ESP32S3_EYE)
// ============================================================
// ESP-S3-EYE（当前使用）——乐鑫官方ESP32-S3摄像头开发板
// ============================================================
#define CAMERA_MODULE_NAME "ESP-S3-EYE"   // 模组名称字符串
#define PWDN_GPIO_NUM -1      // 无掉电引脚
#define RESET_GPIO_NUM -1     // 无硬件复位引脚
#define XCLK_GPIO_NUM 15      // 外部时钟：GPIO15
#define SIOD_GPIO_NUM 4       // SCCB数据：GPIO4
#define SIOC_GPIO_NUM 5       // SCCB时钟：GPIO5
#define Y2_GPIO_NUM 11        // 数据位0：GPIO11
#define Y3_GPIO_NUM 9         // 数据位1：GPIO9
#define Y4_GPIO_NUM 8         // 数据位2：GPIO8
#define Y5_GPIO_NUM 10        // 数据位3：GPIO10
#define Y6_GPIO_NUM 12        // 数据位4：GPIO12
#define Y7_GPIO_NUM 18        // 数据位5：GPIO18
#define Y8_GPIO_NUM 17        // 数据位6：GPIO17
#define Y9_GPIO_NUM 16        // 数据位7：GPIO16
#define VSYNC_GPIO_NUM 6      // 垂直同步：GPIO6
#define HREF_GPIO_NUM 7       // 水平参考：GPIO7
#define PCLK_GPIO_NUM 13      // 像素时钟：GPIO13

#elif defined(CAMERA_MODEL_DFRobot_FireBeetle2_ESP32S3) || defined(CAMERA_MODEL_DFRobot_Romeo_ESP32S3)
// DFRobot FireBeetle2 / Romeo ESP32S3摄像头引脚配置
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     45
#define SIOD_GPIO_NUM     1
#define SIOC_GPIO_NUM     2
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       46
#define Y7_GPIO_NUM       8
#define Y6_GPIO_NUM       7
#define Y5_GPIO_NUM       4
#define Y4_GPIO_NUM       41
#define Y3_GPIO_NUM       40
#define Y2_GPIO_NUM       39
#define VSYNC_GPIO_NUM    6
#define HREF_GPIO_NUM     42
#define PCLK_GPIO_NUM     5

#else
// 未选择任何摄像头型号时编译报错
#error "Camera model not selected"
#endif

// 摄像头外部时钟频率：15MHz
#define XCLK_FREQ_HZ 15000000

// C++兼容：确保函数以C链接方式编译，可被C++代码调用
#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief 初始化并注册摄像头模块
     * 
     * 配置摄像头硬件参数并启动帧采集任务，采集到的帧通过队列输出。
     * 
     * @param pixformat    像素格式，可选值：
     *                     - PIXFORMAT_RGB565   16位RGB彩色
     *                     - PIXFORMAT_YUV422   YUV色彩空间
     *                     - PIXFORMAT_GRAYSC   灰度图（8位）
     *                     - PIXFORMAT_JPEG     JPEG压缩格式
     *                     - PIXFORMAT_RGB888   24位RGB彩色
     *                     - PIXFORMAT_RAW      原始RAW数据
     *                     - PIXFORMAT_RGB444   12位RGB
     *                     - PIXFORMAT_RGB555   15位RGB
     * @param frame_size   帧分辨率，可选值从96x96到QSXGA(2560x1920)
     * @param fb_count     帧缓冲数量（>1启用双/多缓冲，提高帧率）
     */
    void register_camera(const pixformat_t pixel_fromat,
                         const framesize_t frame_size,
                         const uint8_t fb_count,
                         const QueueHandle_t frame_o);

#ifdef __cplusplus
}
#endif
