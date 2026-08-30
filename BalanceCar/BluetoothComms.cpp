/**
 * @file BluetoothComms.cpp
 * @brief BLE蓝牙通信实现
 * 
 * 基于Nordic UART Service (NUS)的BLE串口通信：
 * - TX特征：通知属性，用于发送遥测和响应
 * - RX特征：写属性，用于接收命令
 * 
 * 支持命令：SAVE / ZERO / DEFAULTS / RUN / MOVE / SET / STATUS / PARAMS
 * 
 * 发送采用缓冲+分包机制：每包最大20字节，间隔2ms，避免BLE拥塞。
 */

#include "BluetoothComms.h"
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

namespace {
// 全局指针：BLE回调函数需要访问BluetoothComms实例
BluetoothComms *activeComms = nullptr;

/**
 * @brief BLE服务端连接/断开回调类
 * 
 * 客户端连接或断开时触发，转发给activeComms实例。
 */
class BalanceBleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    if (activeComms != nullptr) {
      activeComms->onBleConnected();
    }
  }
  void onDisconnect(BLEServer *server) override {
    if (activeComms != nullptr) {
      activeComms->onBleDisconnected();
    }
    BLEDevice::startAdvertising();  // 断开后重新广播，等待下一次连接
  }
};

/**
 * @brief BLE接收特征写回调类
 * 
 * 客户端写入数据时触发，解析命令并转发给activeComms。
 */
class BalanceBleRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    if (activeComms == nullptr) {
      return;
    }
    auto raw = characteristic->getValue();
    String command(raw.c_str());
    activeComms->onCommandWritten(command);
  }
};

/**
 * @brief 规范化命令字符串
 * 
 * 去除回车、换行符，去除首尾空白，方便命令解析。
 */
String normalizedCommand(String command) {
  command.replace("\r", "");
  command.replace("\n", "");
  command.trim();
  return command;
}
}  // namespace

/**
 * @brief 初始化BLE通信
 * 
 * 流程：
 * 1. 保存参数和遥测引用
 * 2. 初始化BLE设备名，设置MTU=185字节
 * 3. 创建服务和两个特征（TX通知、RX写）
 * 4. 注册连接/断开回调和写回调
 * 5. 启动广播
 */
void BluetoothComms::begin(BalanceParams &params, BalanceTelemetry &telemetry) {
  params_ = &params;
  telemetry_ = &telemetry;
  activeComms = this;  // 设置全局指针供回调使用

  // 初始化BLE设备
  BLEDevice::init(COMMS_BLUETOOTH_NAME);
  BLEDevice::setMTU(185);  // 增大MTU，提升传输效率

  // 创建服务端
  server_ = BLEDevice::createServer();
  server_->setCallbacks(new BalanceBleServerCallbacks());

  // 创建NUS服务
  BLEService *service = server_->createService(COMMS_BLE_SERVICE_UUID);

  // TX特征：可读+通知（发送数据给客户端）
  txCharacteristic_ = service->createCharacteristic(
      COMMS_BLE_TX_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  txCharacteristic_->addDescriptor(new BLE2902());  // CCC描述符（通知必需）
  txCharacteristic_->setValue("Balance Car-06 ready");

  // RX特征：可写+无响应写（接收客户端命令）
  BLECharacteristic *rxCharacteristic = service->createCharacteristic(
      COMMS_BLE_RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rxCharacteristic->setCallbacks(new BalanceBleRxCallbacks());

  // 启动服务
  service->start();

  // 配置并启动广播
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(COMMS_BLE_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->setMinPreferred(0x06);
  advertising->setMaxPreferred(0x12);
  BLEDevice::startAdvertising();

  // 串口打印BLE信息
  DEBUG_SERIAL.print("BLE name: ");
  DEBUG_SERIAL.println(COMMS_BLUETOOTH_NAME);
  DEBUG_SERIAL.print("BLE service: ");
  DEBUG_SERIAL.println(COMMS_BLE_SERVICE_UUID);
}

/**
 * @brief 主循环处理函数
 * 
 * 每次调用：
 * 1. 未连接直接返回
 * 2. 刷新待发送缓冲（分包发送）
 * 3. 缓冲为空且到达周期时发送新遥测帧
 */
void BluetoothComms::handle() {
  if (!connected_) {
    return;
  }

  // 先把已有的待发数据发完
  flushPendingTx();
  if (pendingTx_.length() > 0) {
    return;  // 还有数据待发，不追加新帧
  }

  // 定时发送遥测
  const uint32_t now = millis();
  if (now - lastNotifyMs_ >= COMMS_BLE_NOTIFY_PERIOD_MS) {
    lastNotifyMs_ = now;
    sendStatus();     // 组装状态帧
    flushPendingTx(); // 立即开始发送
  }
}

/** @brief 客户端连接回调：置位标志，发送欢迎消息 */
void BluetoothComms::onBleConnected() {
  connected_ = true;
  sendText("OK connected");
}

/**
 * @brief 客户端断开回调
 * 
 * 清除连接标志。根据COMMS_KEEP_RUNNING_ON_DISCONNECT配置，
 * 断开后可能停止运行（安全停机）或保持继续运行。
 */
void BluetoothComms::onBleDisconnected() {
  connected_ = false;
#if !COMMS_KEEP_RUNNING_ON_DISCONNECT
  // 断开即停机（安全模式）
  if (telemetry_ != nullptr) {
    telemetry_->running = false;
  }
#endif
}

/**
 * @brief 命令解析与处理
 * 
 * 支持的命令（不区分大小写）：
 * - SAVE：保存参数到NVS
 * - ZERO：零点校准
 * - DEFAULTS：恢复默认参数
 * - RUN 0/1：启停平衡控制
 * - MOVE speed turn：手动控制速度和转向（关闭视觉循线）
 * - SET key value：设置单个参数
 * - STATUS：请求一帧状态
 * - PARAMS：请求所有参数列表
 * 
 * @param command 原始命令字符串
 */
void BluetoothComms::onCommandWritten(const String &command) {
  if (params_ == nullptr || telemetry_ == nullptr) {
    sendText("ERR not-ready");
    return;
  }

  String cmd = normalizedCommand(command);
  if (cmd.length() == 0) {
    return;
  }

  String upper = cmd;
  upper.toUpperCase();

  // ===== SAVE：保存参数 =====
  if (upper == "SAVE") {
    saveRequested_ = true;
    sendText("OK save");
    return;
  }

  // ===== ZERO：零点校准 =====
  if (upper == "ZERO") {
    zeroRequested_ = true;
    sendText("OK zero-fixed");
    return;
  }

  // ===== DEFAULTS：恢复默认 =====
  if (upper == "DEFAULTS") {
    defaultsRequested_ = true;
    sendText("OK defaults");
    return;
  }

  // ===== RUN：启停控制 =====
  if (upper.startsWith("RUN")) {
    const int separator = cmd.indexOf(' ');
    // RUN 1=启动，RUN 0=停止
    telemetry_->running = separator >= 0 && cmd.substring(separator + 1).toInt() != 0;
    telemetry_->stopReason = telemetry_->running ? STOP_REASON_NONE : STOP_REASON_RUN_OFF;
    sendText(telemetry_->running ? "OK run 1" : "OK run 0");
    return;
  }

  // ===== MOVE：手动速度+转向控制 =====
  if (upper.startsWith("MOVE ")) {
    const int firstSpace = cmd.indexOf(' ');
    const int secondSpace = cmd.indexOf(' ', firstSpace + 1);
    if (secondSpace < 0) {
      sendText("ERR usage MOVE speed turn");
      return;
    }
    // 手动模式下关闭视觉循线
    params_->visionEnabled = false;
    params_->visionAutoSpeed = false;
    // 解析速度和转向，带限幅
    params_->targetSpeed = constrain(cmd.substring(firstSpace + 1, secondSpace).toFloat(),
                                     -1000.0f, 1000.0f);
    params_->targetTurn = constrain(cmd.substring(secondSpace + 1).toFloat(), -300.0f, 300.0f);
    telemetry_->running = true;
    telemetry_->stopReason = STOP_REASON_NONE;
    sendText("OK move");
    return;
  }

  // ===== SET：设置单个参数 =====
  if (upper.startsWith("SET ")) {
    const int firstSpace = cmd.indexOf(' ');
    const int secondSpace = cmd.indexOf(' ', firstSpace + 1);
    if (secondSpace < 0) {
      sendText("ERR usage SET key value");
      return;
    }
    const String key = cmd.substring(firstSpace + 1, secondSpace);
    const float value = cmd.substring(secondSpace + 1).toFloat();
    setParam(key, value);
    sendText("OK set " + key);
    return;
  }

  // ===== STATUS：请求状态 =====
  if (upper == "STATUS") {
    sendStatus();
    return;
  }

  // ===== PARAMS：请求参数列表 =====
  if (upper == "PARAMS") {
    sendParams();
    return;
  }

  // 未知命令
  sendText("ERR unknown-command");
}

/** @brief 返回当前连接状态 */
bool BluetoothComms::connected() const {
  return connected_;
}

/**
 * @brief 读取并清除保存请求标志
 * 
 * 采用"读取即清除"模式，主循环调用后标志复位，
 * 确保每个请求只被处理一次。
 */
bool BluetoothComms::takeSaveRequested() {
  const bool requested = saveRequested_;
  saveRequested_ = false;
  return requested;
}

/** @brief 读取并清除零点校准请求 */
bool BluetoothComms::takeZeroRequested() {
  const bool requested = zeroRequested_;
  zeroRequested_ = false;
  return requested;
}

/** @brief 读取并清除恢复默认请求 */
bool BluetoothComms::takeDefaultsRequested() {
  const bool requested = defaultsRequested_;
  defaultsRequested_ = false;
  return requested;
}

/**
 * @brief 追加文本到发送缓冲
 * 
 * 自动追加换行符。缓冲超过1800字节时清空（防溢出）。
 * 实际发送由flushPendingTx()在主循环中完成。
 */
void BluetoothComms::sendText(const String &text) {
  if (txCharacteristic_ == nullptr) {
    return;
  }
  // 缓冲溢出保护：超过1800字节清空重来
  if (pendingTx_.length() + text.length() + 1 > 1800) {
    pendingTx_ = "";
    pendingTxOffset_ = 0;
  }
  pendingTx_ += text;
  pendingTx_ += '\n';
}

/**
 * @brief 分包发送待发缓冲
 * 
 * BLE默认每包最大20字节，间隔至少2ms防止拥塞。
 * 优先按换行符整行发送，不足一行则截断发送。
 */
void BluetoothComms::flushPendingTx() {
  if (txCharacteristic_ == nullptr || !connected_ || pendingTx_.length() == 0) {
    return;
  }

  // 发送间隔限流
  const uint32_t now = millis();
  if (lastTxChunkMs_ != 0 && now - lastTxChunkMs_ < COMMS_BLE_TX_CHUNK_INTERVAL_MS) {
    return;
  }

  // 计算本次发送的结束位置
  int end = pendingTx_.indexOf('\n', pendingTxOffset_);
  if (end >= 0 && end - pendingTxOffset_ + 1 <= COMMS_BLE_TX_CHUNK_SIZE) {
    // 整行发送（不超过单包大小）
    end += 1;
  } else {
    // 截断发送（长行分多包）
    end = pendingTxOffset_ + COMMS_BLE_TX_CHUNK_SIZE;
  }

  // 提取并发送一个分片
  const String chunk = pendingTx_.substring(pendingTxOffset_, end);
  txCharacteristic_->setValue(chunk.c_str());
  txCharacteristic_->notify();

  lastTxChunkMs_ = now;
  pendingTxOffset_ += chunk.length();

  // 全部发完则清空缓冲
  if (pendingTxOffset_ >= pendingTx_.length()) {
    pendingTx_ = "";
    pendingTxOffset_ = 0;
  }
}

/**
 * @brief 组装并发送一帧遥测状态
 * 
 * 多行CSV格式，每行以类型字母开头：
 * - A,angle,gyro,running,stopReason  姿态与运行状态
 * - V,speed,targetSpeed,targetTurn   速度与转向
 * - M,leftPwm,rightPwm,balancePwm    电机PWM
 * - W,leftSpeed,rightSpeed           轮速
 * - L,heading,confidence,lineTurn    循线数据
 * - C,readOk,valid,offset,type,conf,err,rx,age  摄像头总线状态
 * - U,loopUs,angleOffset             性能与零点
 */
void BluetoothComms::sendStatus() {
  if (params_ == nullptr || telemetry_ == nullptr) {
    sendText("E,not-ready");
    return;
  }

  // 数值限幅，保证字符串长度可控
  const long angle10 = constrain(lroundf(telemetry_->angle * 10.0f), -9999L, 9999L);
  const long gyro10 = constrain(lroundf(telemetry_->gyroRate * 10.0f), -9999L, 9999L);
  const long speed = constrain(lroundf(telemetry_->speed), -99999L, 99999L);
  const long targetSpeed = constrain(lroundf(params_->targetSpeed), -9999L, 9999L);
  const long targetTurn = constrain(lroundf(params_->targetTurn), -999L, 999L);
  const long balancePwm = constrain(lroundf(telemetry_->pwm), -9999L, 9999L);
  const long leftSpeed = constrain(lroundf(telemetry_->leftSpeed), -99999L, 99999L);
  const long rightSpeed = constrain(lroundf(telemetry_->rightSpeed), -99999L, 99999L);
  const long cameraAge = constrain((long)telemetry_->cameraAgeMs, 0L, 99999L);

  // A行：角度、角速度、运行状态、停机原因
  sendText("A," + String(angle10) + "," +
           String(gyro10) + "," +
           String(telemetry_->running ? 1 : 0) + "," +
           String(telemetry_->stopReason));
  // V行：速度、目标速度、目标转向
  sendText("V," + String(speed) + "," +
           String(targetSpeed) + "," +
           String(targetTurn));
  // M行：左右PWM、直立环PWM
  sendText("M," + String(telemetry_->leftPwm) + "," +
           String(telemetry_->rightPwm) + "," +
           String(balancePwm));
  // W行：左右轮速度
  sendText("W," + String(leftSpeed) + "," +
           String(rightSpeed));
  // L行：循线航向、置信度、转向量
  sendText("L," + String(telemetry_->lineHeading) + "," +
           String(telemetry_->lineConfidence) + "," +
           String((int)lroundf(telemetry_->lineTurn)));
  // C行：摄像头状态
  sendText("C," + String(telemetry_->cameraReadOk ? 1 : 0) + "," +
           String(telemetry_->cameraOk ? 1 : 0) + "," +
           String(telemetry_->lineOffset) + "," +
           String(telemetry_->lineType) + "," +
           String(telemetry_->lineConfidence) + "," +
           String(telemetry_->cameraError) + "," +
           String(telemetry_->cameraReceived) + "," +
           String(cameraAge));
  // U行：循环耗时、零点偏移
  sendText("U," + String(telemetry_->loopUs) + "," +
           String((int)lroundf(params_->angleOffset * 10.0f)));
}

/**
 * @brief 发送所有当前参数（P,key,value格式）
 * 
 * 上位机收到后可显示完整参数面板，方便调参。
 */
void BluetoothComms::sendParams() {
  if (params_ == nullptr || telemetry_ == nullptr) {
    sendText("E,not-ready");
    return;
  }
  sendText("P,zero," + String(params_->angleOffset, 2));
  sendText("P,targetSpeed," + String(params_->targetSpeed, 0));
  sendText("P,targetTurn," + String(params_->targetTurn, 0));
  sendText("P,bkp," + String(params_->balanceKp, 3));
  sendText("P,bkd," + String(params_->balanceKd, 3));
  sendText("P,skp," + String(params_->speedKp, 5));
  sendText("P,ski," + String(params_->speedKi, 5));
  sendText("P,tkp," + String(params_->turnKp, 3));
  sendText("P,dead," + String(params_->deadband, 1));
  sendText("P,deadL," + String(params_->leftDeadband, 1));
  sendText("P,deadR," + String(params_->rightDeadband, 1));
  sendText("P,mSign," + String(params_->motorSign, 0));
  sendText("P,vSign," + String(params_->speedSign, 0));
  sendText("P,axis," + String(params_->axis));
  sendText("P,pwmLimit," + String(params_->motorPwmLimit, 0));
  sendText("P,slew," + String(params_->motorSlewStep, 0));
  sendText("P,fallLimit," + String(params_->fallAngleLimit, 1));
  sendText("P,vision," + String(params_->visionEnabled ? 1 : 0));
  sendText("P,autoSpeed," + String(params_->visionAutoSpeed ? 1 : 0));
}

/**
 * @brief 设置单个参数（带范围限幅）
 * 
 * 支持的参数key：
 * - balanceKp / balanceKd：直立环PD参数
 * - speedKp / speedKi：速度环PI参数
 * - turnKp：转向环比例
 * - targetSpeed / targetTurn：目标速度/转向
 * - deadband / deadL / deadR：死区补偿
 * - motorSign / speedSign：方向符号
 * - axis：平衡轴选择（0/1）
 * - motorPwmLimit / motorSlewStep：PWM限制
 * - fallAngleLimit：倾倒保护角度
 * - visionEnabled / visionAutoSpeed：视觉循线开关
 * 
 * 所有参数修改后，angleOffset重置为机械零点。
 */
void BluetoothComms::setParam(const String &key, float value) {
  if (params_ == nullptr) {
    return;
  }
  if (key.equalsIgnoreCase("balanceKp")) {
    params_->balanceKp = constrain(value, 0.0f, 300.0f);
  } else if (key.equalsIgnoreCase("balanceKd")) {
    params_->balanceKd = constrain(value, 0.0f, 30.0f);
  } else if (key.equalsIgnoreCase("speedKp")) {
    params_->speedKp = constrain(value, 0.0f, 5.0f);
  } else if (key.equalsIgnoreCase("speedKi")) {
    params_->speedKi = constrain(value, 0.0f, 1.0f);
  } else if (key.equalsIgnoreCase("turnKp")) {
    params_->turnKp = constrain(value, 0.0f, 10.0f);
  } else if (key.equalsIgnoreCase("targetSpeed")) {
    params_->targetSpeed = constrain(value, -1000.0f, 1000.0f);
  } else if (key.equalsIgnoreCase("targetTurn")) {
    params_->targetTurn = constrain(value, -300.0f, 300.0f);
  } else if (key.equalsIgnoreCase("deadband")) {
    // 统一设置左右死区
    params_->deadband = constrain(value, 0.0f, 200.0f);
    params_->leftDeadband = params_->deadband;
    params_->rightDeadband = params_->deadband;
  } else if (key.equalsIgnoreCase("leftDeadband") || key.equalsIgnoreCase("deadL")) {
    params_->leftDeadband = constrain(value, 0.0f, 250.0f);
    params_->deadband = (params_->leftDeadband + params_->rightDeadband) * 0.5f;
  } else if (key.equalsIgnoreCase("rightDeadband") || key.equalsIgnoreCase("deadR")) {
    params_->rightDeadband = constrain(value, 0.0f, 250.0f);
    params_->deadband = (params_->leftDeadband + params_->rightDeadband) * 0.5f;
  } else if (key.equalsIgnoreCase("motorSign")) {
    params_->motorSign = value < 0.0f ? -1.0f : 1.0f;
  } else if (key.equalsIgnoreCase("speedSign")) {
    params_->speedSign = value < 0.0f ? -1.0f : 1.0f;
  } else if (key.equalsIgnoreCase("axis")) {
    params_->axis = value < 0.5f ? 0 : 1;
  } else if (key.equalsIgnoreCase("motorPwmLimit")) {
    params_->motorPwmLimit = constrain(value, 0.0f, (float)PWM_MAX_DUTY);
  } else if (key.equalsIgnoreCase("motorSlewStep")) {
    params_->motorSlewStep = constrain(value, 1.0f, (float)PWM_MAX_DUTY);
  } else if (key.equalsIgnoreCase("fallAngleLimit")) {
    params_->fallAngleLimit = constrain(value, 10.0f, 85.0f);
  } else if (key.equalsIgnoreCase("visionEnabled")) {
    params_->visionEnabled = value >= 0.5f;
  } else if (key.equalsIgnoreCase("visionAutoSpeed")) {
    params_->visionAutoSpeed = value >= 0.5f;
  }
  // 修改参数后重置零点为机械零点（防止意外偏移）
  params_->angleOffset = MECHANICAL_ZERO_ANGLE_DEG;
}
