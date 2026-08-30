/**
 * @file Camera.cpp
 * @brief 视觉循线摄像头I2C读取实现
 * 
 * I2C通信流程：
 *   1. 主机写1字节寄存器地址（0x01）
 *   2. 主机读4字节检测结果
 * 
 * 包含总线状态统计、错误处理、结果解析和转向量计算。
 */

#include "Camera.h"

namespace {
// ========== 内部状态变量 ==========
bool cameraInitialized = false;                    // 初始化标志
CameraDetection lastDetection = {0, 128, 0, 0};    // 上次有效检测结果（失败时返回此值）

// I2C总线状态统计
CameraBusStatus busStatus = {
    false,          // initialized
    false,          // readOk
    CAMERA_ERROR_NOT_INITIALIZED,  // error
    0,              // received
    sizeof(CameraDetection),  // expected = 4
    0,              // okCount
    0,              // failCount
    0,              // lastOkMs
};

/**
 * @brief 赛道类型限幅（0~3）
 */
uint8_t clampTrackType(uint8_t type) {
  return type > 3 ? 3 : type;
}

/**
 * @brief 置信度限幅（0~100）
 */
uint8_t clampConfidence(uint8_t confidence) {
  return confidence > 100 ? 100 : confidence;
}

/**
 * @brief 标记读取成功，更新统计
 */
void markReadOk(uint8_t received) {
  busStatus.readOk = true;
  busStatus.error = CAMERA_ERROR_OK;
  busStatus.received = received;
  busStatus.okCount++;
  busStatus.lastOkMs = millis();
}

/**
 * @brief 标记读取失败，更新统计
 */
void markReadFail(uint8_t error, uint8_t received) {
  busStatus.readOk = false;
  busStatus.error = error;
  busStatus.received = received;
  busStatus.failCount++;
}
}  // namespace

/**
 * @brief 初始化摄像头I2C接口
 * 
 * 配置I2C引脚、时钟、超时，标记初始化完成。
 * @return 始终返回true
 */
bool Camera_Init(void) {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_FREQUENCY);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  cameraInitialized = true;
  busStatus.initialized = true;
  busStatus.expected = sizeof(CameraDetection);
  return true;
}

/**
 * @brief 读取一次摄像头循线检测结果
 * 
 * 通信流程：
 * 1. 向从机写寄存器地址0x01（指定要读取的数据寄存器）
 * 2. 请求读取4字节数据
 * 3. 解析并保存结果
 * 
 * 失败时返回上次有效值但置信度清零，确保上层有降级数据可用。
 * 
 * @param result 输出：检测结果
 * @return true=成功，false=失败
 */
bool Camera_ReadDetection(CameraDetection *result) {
  // 参数校验
  if (result == nullptr) {
    markReadFail(CAMERA_ERROR_BAD_ARGUMENT, 0);
    return false;
  }

  // 懒加载：未初始化则自动初始化
  if (!cameraInitialized) {
    Camera_Init();
  }

  // ===== 第一步：写寄存器地址0x01 =====
  Wire.beginTransmission((uint8_t)CAMERA_I2C_ADDRESS);
  Wire.write(0x01);  // 指定读取寄存器0x01
  const uint8_t txError = Wire.endTransmission();

  // 写失败：返回上次结果，置信度清零
  if (txError != 0) {
    *result = lastDetection;
    result->length = 0;  // 置信度清零表示数据无效
    markReadFail(txError, 0);
    return false;
  }

  // ===== 第二步：读取4字节数据 =====
  const uint8_t packetSize = sizeof(CameraDetection);
  const uint8_t received = Wire.requestFrom((uint8_t)CAMERA_I2C_ADDRESS, packetSize);

  // 字节数不匹配：清空缓冲，返回上次结果
  if (received != packetSize) {
    while (Wire.available()) {
      Wire.read();  // 丢弃剩余字节
    }
    *result = lastDetection;
    result->length = 0;
    markReadFail(CAMERA_ERROR_RX_SHORT, received);
    return false;
  }

  // 解析4字节数据
  result->centerX = Wire.read();
  result->centerY = Wire.read();
  result->width = clampTrackType(Wire.read());
  result->length = clampConfidence(Wire.read());

  // 保存为上次有效值，更新成功统计
  lastDetection = *result;
  markReadOk(received);
  return true;
}

/**
 * @brief 串口打印检测结果（调试用）
 */
void Camera_PrintResult(const CameraDetection *result) {
  if (result == nullptr) {
    return;
  }
  DEBUG_SERIAL.print("cam heading:");
  DEBUG_SERIAL.print(Camera_HeadingDeg(result));
  DEBUG_SERIAL.print(",offset:");
  DEBUG_SERIAL.print(Camera_Offset(result));
  DEBUG_SERIAL.print(",type:");
  DEBUG_SERIAL.print(result->width);
  DEBUG_SERIAL.print(",conf:");
  DEBUG_SERIAL.println(result->length);
}

/** @brief 获取总线状态快照 */
CameraBusStatus Camera_GetBusStatus(void) {
  return busStatus;
}

/**
 * @brief 错误码转文字描述
 * 
 * 1~5为Wire库标准I2C错误码，240+为自定义错误码。
 */
const char *Camera_ErrorText(uint8_t error) {
  switch (error) {
    case CAMERA_ERROR_OK:
      return "ok";
    case 1:
      return "tx-too-long";    // 数据过长
    case 2:
      return "addr-nack";      // 地址无应答（设备不存在）
    case 3:
      return "data-nack";      // 数据无应答
    case 4:
      return "tx-other";       // 其他发送错误
    case 5:
      return "timeout";        // 超时
    case CAMERA_ERROR_NOT_INITIALIZED:
      return "not-init";
    case CAMERA_ERROR_BAD_ARGUMENT:
      return "bad-arg";
    case CAMERA_ERROR_RX_SHORT:
      return "rx-short";
    case CAMERA_ERROR_DISABLED:
      return "disabled";
    default:
      return "unknown";
  }
}

/**
 * @brief 航向角：centerX字节直接按int8_t解释
 * @return 航向角（度），右偏为正，范围-90~+90
 */
int8_t Camera_HeadingDeg(const CameraDetection *result) {
  if (result == nullptr) {
    return 0;
  }
  return (int8_t)result->centerX;
}

/**
 * @brief 横向偏移：centerY - 128基准
 * @return 偏移量（像素），正=偏右，负=偏左，范围-128~+127
 */
int Camera_Offset(const CameraDetection *result) {
  if (result == nullptr) {
    return 0;
  }
  return (int)result->centerY - 128;
}

/**
 * @brief 计算转向量（核心循线控制算法）
 * 
 * 转向公式：
 *   turn = turnSign × (centerKp × offset + headingKp × heading) × (1 + curveGain × type)
 * 
 * 偏移和航向角联合控制：
 * - 偏移项：纠正车身与赛道中心的横向距离
 * - 航向项：纠正车身朝向与赛道方向的夹角
 * - 弯道增益：弯道越大转向越强（可选，curveGain=0时禁用）
 * 
 * @param result 检测结果
 * @return 转向量，限幅 ±LINE_FOLLOW_TURN_MAX；置信度不足返回0
 */
float Camera_ComputeTurn(const CameraDetection *result) {
  // 置信度不足：不转向，保持直行
  if (result == nullptr || result->length < CAMERA_MIN_CONFIDENCE) {
    return 0.0f;
  }

  const float offset = (float)Camera_Offset(result);
  const float heading = (float)Camera_HeadingDeg(result);

  // 弯道增益系数：弯道类型越大，转向越强
  const float curveGain = 1.0f + LINE_FOLLOW_CURVE_GAIN * (float)clampTrackType(result->width);

  // 转向量 = 方向符号 × (偏移比例项 + 航向比例项) × 弯道增益
  const float turn = LINE_FOLLOW_TURN_SIGN *
                     (LINE_FOLLOW_CENTER_KP * offset + LINE_FOLLOW_HEADING_KP * heading) *
                     curveGain;

  // 限幅输出
  return constrain(turn, -LINE_FOLLOW_TURN_MAX, LINE_FOLLOW_TURN_MAX);
}
