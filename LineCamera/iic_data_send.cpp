/**
 * @file iic_data_send.cpp
 * @brief I2C从机模式数据发送实现
 * 
 * ESP32配置为I2C从机设备（地址0x52），等待主控MCU读取循线检测结果。
 * 使用Arduino Wire库实现I2C从机通信。
 * 通信协议：
 *   - 主控先写1字节寄存器地址（当前仅支持0x01）
 *   - 主控再读4字节数据：center_x, center_y, detection_width, detection_length
 * 
 * 内部通过FreeRTOS任务持续从队列接收最新检测结果，更新发送缓存。
 */

#include "iic_data_send.hpp"
#include "Wire.h"

// I2C从机设备地址（7位地址）
#define I2C_SLAVE_ADDRESS 0x52

// 输入队列：从循线检测任务接收结果数据
static QueueHandle_t xQueueResultI = NULL;
// 输出队列（预留，当前未使用）
static QueueHandle_t xQueueResultO = NULL;

// 日志标签
static const char *TAG = "iic_data_send";

// I2C引脚配置（ESP32-S3）
static const int sdaPin = 47;       // SDA数据线：GPIO47
static const int sclPin = 48;       // SCL时钟线：GPIO48
static const uint32_t i2cFrequency = 100000;  // I2C时钟频率：100kHz（标准模式）

// 待发送的检测数据（从队列接收的最新结果）
static iic_send_data_t send_data = {0, 128, 0, 0};

// 当前选中的寄存器地址（主控写入）
static uint8_t selectedRegister = 0x01;

// I2C发送缓存数组（4字节），主控读取时直接返回此数组
static uint8_t data[4] = {0, 128, 0, 0};

/**
 * @brief 更新发送缓存数据
 * 
 * 将send_data结构体的4个字段依次拷贝到data字节数组中，
 * 供I2C读取回调直接发送。
 */
static void update_data_cache() {
  data[0] = send_data.center_x;
  data[1] = send_data.center_y;
  data[2] = send_data.detection_width;
  data[3] = send_data.detection_length;
}

/**
 * @brief I2C接收回调函数
 * 
 * 当主控向从机写入数据时触发。
 * 用于接收寄存器地址（1字节），主控后续读取将返回对应寄存器的数据。
 * 
 * @param len 接收到的字节数
 */
static void iic_receive(int len) {
  // 循环读取所有接收到的字节
  while (Wire.available()) {
    // 最后写入的字节作为寄存器地址
    selectedRegister = Wire.read();
  }
}

/**
 * @brief I2C请求回调函数
 * 
 * 当主控从从机读取数据时触发。
 * 根据当前选中的寄存器地址，返回对应的数据。
 * 当前仅实现寄存器0x01（4字节检测结果）。
 */
static void iic_request() {
  // 仅响应寄存器0x01的读取请求
  if (selectedRegister == 0x01) {
    update_data_cache();               // 确保缓存为最新数据
    Wire.slaveWrite(data, sizeof(data)); // 发送4字节数据
  }
}

/**
 * @brief I2C数据发送主任务
 * 
 * FreeRTOS任务函数，死循环运行：
 * 1. 初始化Wire库为I2C从机模式
 * 2. 注册接收和请求回调函数
 * 3. 阻塞等待队列中的检测结果，收到后更新缓存
 * 
 * @param arg 任务参数（未使用）
 */
static void task_process_handler(void *arg) {
  // 初始化I2C从机：设置地址、引脚、频率
  Wire.begin((uint8_t)I2C_SLAVE_ADDRESS, sdaPin, sclPin, i2cFrequency);
  
  // 注册I2C事件回调
  Wire.onReceive(iic_receive);   // 主控写数据时触发
  Wire.onRequest(iic_request);   // 主控读数据时触发

  // 主循环：持续接收检测结果并更新缓存
  while (true) {
    // 阻塞等待队列中的新检测结果
    if (xQueueResultI && xQueueReceive(xQueueResultI, &send_data, portMAX_DELAY)) {
      update_data_cache();  // 收到新数据立即更新发送缓存
    }
  }
}

/**
 * @brief 注册并启动I2C数据发送模块
 * 
 * 保存队列句柄，创建FreeRTOS任务运行I2C从机通信。
 * 任务绑定到Core 1，优先级5，栈大小4KB。
 * 
 * @param result_i  输入队列句柄（循线结果输入）
 * @param result_o  输出队列句柄（预留）
 */
void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o) {
  xQueueResultI = result_i;
  xQueueResultO = result_o;
  
  // 创建任务：任务函数、名称、栈4KB、无参数、优先级5、无句柄、Core 1
  xTaskCreatePinnedToCore(task_process_handler, TAG, 4 * 1024, NULL, 5, NULL, 1);
}
