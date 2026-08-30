/**
 * @file camera_setting.c
 * @brief ESP32摄像头初始化与帧采集模块
 * 
 * 本文件负责配置并初始化ESP32摄像头硬件，创建独立任务持续采集图像帧，
 * 并通过FreeRTOS队列将帧数据传递给下游处理模块（如循线检测）。
 * 当前使用的摄像头模组为ESP-S3-EYE（ESP32-S3芯片）。
 */

#include "camera_setting.h"
#include "esp_log.h"
#include "esp_system.h"

// 日志标签，用于ESP_LOG系列宏输出调试信息
static const char *TAG = "camera";

// 输出队列句柄：用于将采集到的摄像头帧发送给下游处理任务
static QueueHandle_t xQueueFrameO = NULL;

/**
 * @brief 摄像头帧采集任务函数
 * 
 * 这是一个FreeRTOS任务，在独立线程中死循环运行。
 * 持续从摄像头驱动获取最新一帧图像，并通过队列发送出去。
 * 
 * @param arg 任务参数（未使用）
 */
static void task_process_handler(void *arg)
{
    while (true)
    {
        // 从摄像头驱动获取一帧图像数据（阻塞等待，直到有新帧可用）
        camera_fb_t *frame = esp_camera_fb_get();
        if (frame)
        {
            // 将帧指针发送到输出队列，portMAX_DELAY表示无限等待队列空间
            xQueueSend(xQueueFrameO, &frame, portMAX_DELAY);
        }
    }
}

/**
 * @brief 注册并初始化摄像头模块
 * 
 * 配置摄像头引脚、像素格式、分辨率、帧缓冲等参数，初始化硬件，
 * 根据不同传感器型号调整镜像/翻转和图像参数，最后启动采集任务。
 * 
 * @param pixel_fromat 像素格式（如RGB565、灰度、JPEG等）
 * @param frame_size   帧分辨率（如QVGA、VGA等）
 * @param fb_count     帧缓冲数量（多缓冲可提高采集速率）
 * @param frame_o      输出队列句柄，用于传递采集到的帧
 */
void register_camera(const pixformat_t pixel_fromat,
                     const framesize_t frame_size,
                     const uint8_t fb_count,
                     const QueueHandle_t frame_o)
{
    // 打印当前使用的摄像头模组名称
    ESP_LOGI(TAG, "Camera module is %s", CAMERA_MODULE_NAME);

    // —— 特定模组的GPIO特殊配置 ——
    // ESP-EYE和ESP32_CAM_BOARD的IO13、IO14默认为JTAG调试引脚，
    // 若用作普通GPIO需先配置为上拉输入模式
#if CONFIG_CAMERA_MODULE_ESP_EYE || CONFIG_CAMERA_MODULE_ESP32_CAM_BOARD
    gpio_config_t conf;
    conf.mode = GPIO_MODE_INPUT;           // 输入模式
    conf.pull_up_en = GPIO_PULLUP_ENABLE;  // 使能上拉
    conf.pull_down_en = GPIO_PULLDOWN_DISABLE; // 禁能下拉
    conf.intr_type = GPIO_INTR_DISABLE;    // 禁用中断
    conf.pin_bit_mask = 1LL << 13;         // 配置GPIO13
    gpio_config(&conf);
    conf.pin_bit_mask = 1LL << 14;         // 配置GPIO14
    gpio_config(&conf);
#endif

    // —— 摄像头配置结构体初始化 ——
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;  // LEDC PWM通道（用于XCLK时钟）
    config.ledc_timer = LEDC_TIMER_0;      // LEDC定时器

    // 8位并行数据引脚（D0~D7对应Y2~Y9）
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    // 控制与同步信号引脚
    config.pin_xclk = XCLK_GPIO_NUM;       // 外部时钟输出引脚
    config.pin_pclk = PCLK_GPIO_NUM;       // 像素时钟输入引脚
    config.pin_vsync = VSYNC_GPIO_NUM;     // 垂直同步信号引脚
    config.pin_href = HREF_GPIO_NUM;       // 水平参考信号引脚

    // SCCB（I2C兼容）配置引脚，用于读写传感器寄存器
    config.pin_sccb_sda = SIOD_GPIO_NUM;   // SCCB数据线
    config.pin_sccb_scl = SIOC_GPIO_NUM;   // SCCB时钟线

    // 电源与复位引脚
    config.pin_pwdn = PWDN_GPIO_NUM;       // 掉电控制引脚
    config.pin_reset = RESET_GPIO_NUM;     // 复位引脚

    config.xclk_freq_hz = XCLK_FREQ_HZ;    // 外部时钟频率（15MHz）
    config.frame_size = frame_size;        // 帧分辨率
    config.pixel_format = pixel_fromat;    // 像素格式
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY; // 采集模式：缓冲区为空时才抓取新帧
    config.fb_location = CAMERA_FB_IN_PSRAM;   // 帧缓冲存放位置：PSRAM外部RAM
    config.jpeg_quality = 16;              // JPEG压缩质量（数值越小质量越高）
    config.fb_count = fb_count;            // 帧缓冲数量

    // —— 初始化摄像头 ——
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK)
    {
        // 初始化失败，打印错误码并直接返回
        ESP_LOGE(TAG, "Camera init failed with error 0x%x", err);
        return;
    }

    // —— 根据传感器型号调整图像方向 ——
    sensor_t *s = esp_camera_sensor_get();  // 获取传感器对象指针
    if (s->id.PID == OV3660_PID || s->id.PID == OV2640_PID) {
        s->set_vflip(s, 1);  // 垂直翻转（修正传感器默认倒置）
    } else if (s->id.PID == GC0308_PID) {
        s->set_hmirror(s, 0); // 关闭水平镜像
    } else if (s->id.PID == GC032A_PID) {
        s->set_vflip(s, 1);   // 垂直翻转
    }
    
    // —— OV3660专属图像参数微调 ——
    // 初始传感器图像垂直翻转且色彩偏饱和，做适当修正
    if (s->id.PID == OV3660_PID)
    {
        s->set_brightness(s, 1);   // 略微提高亮度
        s->set_saturation(s, -2);  // 降低饱和度
    }

    // 保存输出队列句柄
    xQueueFrameO = frame_o;

    // —— 创建帧采集任务 ——
    // 绑定到Core 1运行，优先级5，栈大小3KB
    xTaskCreatePinnedToCore(task_process_handler, TAG, 3 * 1024, NULL, 5, NULL, 1);
}
