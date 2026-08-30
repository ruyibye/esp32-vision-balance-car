/**
 * @file BluetoothComms.h
 * @brief BLE蓝牙通信类头文件
 * 
 * 基于Nordic UART Service (NUS)的蓝牙串口通信，用于：
 * - 接收上位机命令（启停、调参、保存、归零等）
 * - 周期性发送遥测数据（角度、速度、PWM、摄像头状态等）
 * - 分包发送大数据（BLE每包限制20字节）
 */

#ifndef BLUETOOTH_COMMS_H
#define BLUETOOTH_COMMS_H

#include "Config.h"

// 前向声明（避免在头文件中包含BLE库头文件）
class BLECharacteristic;
class BLEServer;

/**
 * @class BluetoothComms
 * @brief BLE蓝牙通信管理类
 * 
 * 实现BLE串口服务（NUS），支持命令接收和遥测发送。
 * 发送采用缓冲+分包机制，避免BLE带宽限制导致丢包。
 */
class BluetoothComms {
 public:
  /**
   * @brief 初始化BLE通信
   * @param params 控制参数引用（用于读取和修改参数）
   * @param telemetry 遥测数据引用（用于发送状态）
   */
  void begin(BalanceParams &params, BalanceTelemetry &telemetry);

  /** @brief 主循环处理：刷新发送缓冲、定时发送遥测 */
  void handle();

  /** @brief BLE连接回调 */
  void onBleConnected();

  /** @brief BLE断开回调 */
  void onBleDisconnected();

  /**
   * @brief 收到命令回调
   * @param command 命令字符串
   */
  void onCommandWritten(const String &command);

  /** @brief 当前是否已连接 */
  bool connected() const;

  /** @brief 读取并清除"保存参数"请求标志 */
  bool takeSaveRequested();

  /** @brief 读取并清除"零点校准"请求标志 */
  bool takeZeroRequested();

  /** @brief 读取并清除"恢复默认"请求标志 */
  bool takeDefaultsRequested();

 private:
  /**
   * @brief 追加文本到发送缓冲
   * @param text 要发送的文本（自动加换行）
   */
  void sendText(const String &text);

  /** @brief 发送一帧状态遥测（多行CSV格式） */
  void sendStatus();

  /** @brief 发送所有当前参数（P,key,value格式） */
  void sendParams();

  /** @brief 刷新发送缓冲：分包发送待发数据 */
  void flushPendingTx();

  /**
   * @brief 设置单个参数值（带范围限幅）
   * @param key 参数名
   * @param value 参数值
   */
  void setParam(const String &key, float value);

  BLEServer *server_ = nullptr;           // BLE服务端
  BLECharacteristic *txCharacteristic_ = nullptr;  // 发送特征（通知）
  BalanceParams *params_ = nullptr;       // 控制参数指针
  BalanceTelemetry *telemetry_ = nullptr; // 遥测数据指针

  bool connected_ = false;                // 连接状态
  bool saveRequested_ = false;            // 保存参数请求标志
  bool zeroRequested_ = false;            // 零点校准请求标志
  bool defaultsRequested_ = false;        // 恢复默认请求标志

  String pendingTx_;                      // 待发送缓冲
  int pendingTxOffset_ = 0;               // 已发送偏移量
  uint32_t lastNotifyMs_ = 0;             // 上次遥测发送时间
  uint32_t lastTxChunkMs_ = 0;            // 上次分包发送时间
};

#endif
