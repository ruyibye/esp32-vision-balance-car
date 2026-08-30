/**
 * @file line_detection.cpp
 * @brief 黑色赛道带循线检测算法实现
 * 
 * 检测白色背景上的实心黑色赛道带（约2~3cm宽），输出航向角、横向偏移、
 * 赛道类型和置信度。算法流程：
 * 
 * 处理流水线（Pipeline）：
 *   1. 灰度化 + Otsu自适应二值化（含合理性校验，避免空白白纸误判）
 *   2. 逐行扫描：从上一行中心出发，向左右搜索黑→白边缘，行中心=(左+右)/2
 *   3. 单边可见修复：赛道带移出画面时，用已知带宽估算中心
 *   4. 最小二乘拟合行中心 → 横向偏移（近行）+ 航向角（斜率）+ 曲率（中行）
 *   5. 丢线记忆：U型弯道丢失赛道时保持上次转向方向
 * 
 * 输出协议（4字节，与I2C模块一致）：
 *   center_x         = 航向角（int8，单位：度）
 *   center_y         = 128 + 横向偏移像素值
 *   detection_width  = 赛道类型（0=直行，1=缓弯，2=急弯，3=掉头/丢失）
 *   detection_length = 置信度（0~100）
 */

#include "line_detection.hpp"
#include <Arduino.h>
#include <math.h>

// 调试开关：1=逐行打印诊断信息+ASCII帧预览，0=正常比赛模式
#define LINE_DEBUG 0

// 日志标签
static const char *TAG = "line_detection";

// 输入队列：接收摄像头帧指针
static QueueHandle_t xQueueFrameI = NULL;
// 输出队列：发送检测结果
static QueueHandle_t xQueueResultO = NULL;
// 是否将帧缓冲区归还给摄像头驱动
static bool gReturnFB = true;

// 检测结果缓存（全局静态变量）
static iic_send_data_t detect_result = {0, 128, 0, 0};

// ============================================================================
// 像素解码与颜色判断工具函数
// ============================================================================

/**
 * @brief 像素信息结构体
 * 
 * 存储解码后的RGB分量、亮度(luma)和色饱和度(chroma)
 */
struct PixelInfo {
  uint8_t r;       // 红色分量 0~255
  uint8_t g;       // 绿色分量 0~255
  uint8_t b;       // 蓝色分量 0~255
  uint8_t luma;    // 亮度（灰度值）
  uint8_t chroma;  // 色饱和度（最大通道-最小通道）
};

/**
 * @brief 将RGB565格式像素解码为完整颜色信息
 * 
 * 注意：摄像头输出的两字节顺序与直接16位读取假设相反，
 * 需要先交换高低字节，否则黑色会被解码为红色。
 * 
 * @param pixel RGB565格式的16位像素值
 * @return PixelInfo 解码后的颜色信息
 */
static inline PixelInfo decode_rgb565(uint16_t pixel) {
  // 交换高低字节（摄像头字节序与主机相反）
  pixel = (uint16_t)((pixel >> 8) | (pixel << 8));
  
  PixelInfo info;
  // RGB565 → RGB888：左移补低位
  info.r = ((pixel >> 11) & 0x1F) << 3;   // 5位红 → 8位
  info.g = ((pixel >> 5) & 0x3F) << 2;    // 6位绿 → 8位
  info.b = (pixel & 0x1F) << 3;           // 5位蓝 → 8位
  
  // 亮度计算：加权平均（人眼对绿色最敏感）
  info.luma = (uint8_t)((30 * info.r + 59 * info.g + 11 * info.b) / 100);
  
  // 色饱和度：最大通道减最小通道
  const uint8_t maxChannel = max(info.r, max(info.g, info.b));
  const uint8_t minChannel = min(info.r, min(info.g, info.b));
  info.chroma = maxChannel - minChannel;
  
  return info;
}

/**
 * @brief 判断像素是否为红色文字（用于排除赛道旁的红色标记）
 * 
 * @param p 像素信息
 * @return true 是红色文字，false 不是
 */
static inline bool is_red_text(const PixelInfo &p) {
  // 红色显著高于绿和蓝，且有一定饱和度
  return p.r > p.g + 28 && p.r > p.b + 28 && p.chroma > 45;
}

/**
 * @brief 判断像素是否为暗色（黑色赛道）
 * 
 * @param pixel     RGB565像素值
 * @param threshold 亮度阈值
 * @return true 暗色像素，false 亮色像素
 */
static inline bool is_dark(uint16_t pixel, uint8_t threshold) {
  const PixelInfo p = decode_rgb565(pixel);
  // 红色文字排除：避免红色标记被误判为黑色赛道
  if (is_red_text(p)) {
    return false;
  }
  return p.luma <= threshold;
}

// ============================================================================
// ASCII帧预览（调试用）
// ============================================================================

/**
 * @brief 以ASCII字符形式打印摄像头帧（调试工具）
 * 
 * 将图像降采样为64x32字符画，通过串口输出，方便直观查看摄像头画面。
 * 字符映射：'#'=最暗，'+'=较暗，'.'=较亮，' '=最亮，'R'=红色
 * 
 * @param frame 摄像头帧指针
 */
static void print_ascii_frame(const camera_fb_t *frame) {
  const uint16_t *pixels = (const uint16_t *)frame->buf;
  const int w = frame->width;
  const int h = frame->height;
  
  // 降采样到64列32行以适应终端
  const int cols = 64;
  const int rows = 32;
  const int xStep = max(1, w / cols);
  const int yStep = max(1, h / rows);
  
  uint8_t gmin = 255, gmax = 0;  // 亮度范围统计
  uint32_t gsum = 0, gcnt = 0;   // 亮度总和与计数
  
  Serial.println();
  Serial.printf("---- ASCII frame %dx%d (dark='#' bright=' ') ----\r\n", w, h);
  
  for (int y = 0; y < h; y += yStep) {
    const uint16_t *row = pixels + y * w;
    char line[cols + 2];
    int ci = 0;
    for (int x = 0; x < w && ci < cols; x += xStep) {
      const PixelInfo p = decode_rgb565(row[x]);
      const uint8_t L = p.luma;
      
      // 统计亮度分布
      if (L < gmin) gmin = L;
      if (L > gmax) gmax = L;
      gsum += L;
      gcnt++;
      
      // 根据亮度映射为字符
      char c;
      if (is_red_text(p)) {
        c = 'R';        // 红色标记
      } else if (L < 60) {
        c = '#';        // 很暗（黑色赛道）
      } else if (L < 100) {
        c = '+';        // 较暗
      } else if (L < 160) {
        c = '.';        // 较亮
      } else {
        c = ' ';        // 很亮（白色背景）
      }
      line[ci++] = c;
    }
    line[ci] = '\0';
    Serial.println(line);
  }
  
  // 打印亮度统计
  Serial.printf("---- luma min=%d max=%d avg=%d ----\r\n",
                gmin, gmax, gcnt ? (int)(gsum / gcnt) : 0);

  // —— 中心像素字节序校验 ——
  // 摄像头对准赛道中心时中心像素应该是暗色，
  // 分别用原始顺序和交换字节顺序解码，验证哪种是正确的
  const uint16_t centerRaw = pixels[(h / 2) * w + (w / 2)];
  const uint16_t swapped = (uint16_t)((centerRaw >> 8) | (centerRaw << 8));
  const PixelInfo cAsIs = decode_rgb565(centerRaw);
  const PixelInfo cSwap = decode_rgb565(swapped);
  Serial.printf("CENTER raw=0x%04X\r\n", centerRaw);
  Serial.printf("  as-is : R=%3d G=%3d B=%3d luma=%3d\r\n",
                cAsIs.r, cAsIs.g, cAsIs.b, cAsIs.luma);
  Serial.printf("  swapped: R=%3d G=%3d B=%3d luma=%3d\r\n",
                cSwap.r, cSwap.g, cSwap.b, cSwap.luma);
  Serial.println("  (band center should be DARK & neutral: R~=G~=B, all low)");
  Serial.println();
}

// ============================================================================
// Otsu自适应阈值计算
// ============================================================================

/**
 * @brief Otsu算法计算暗色阈值，含合理性校验
 * 
 * 对图像下半部分采样计算亮度直方图，用Otsu法求最佳二值化阈值。
 * 加入三道合理性门限，避免空白白纸被误判为有赛道：
 *   - 对比度≥45（暗亮差距足够大）
 *   - 暗色均值≤120（确实存在深色区域）
 *   - 暗色占比≤55%（赛道不会占据大半画面）
 * 
 * 阈值不取Otsu中点，而是锚定在暗色均值上方30%对比度位置，
 * 防止低对比度时把灰色背景误纳入黑色。
 * 
 * @param frame 摄像头帧
 * @return uint8_t 二值化阈值，返回0表示帧中无有效赛道带
 */
static uint8_t estimate_dark_threshold(const camera_fb_t *frame) {
  const uint16_t *pixels = (const uint16_t *)frame->buf;
  const int w = frame->width;
  const int h = frame->height;
  
  uint32_t hist[32] = {0};  // 32箱亮度直方图（luma/8）
  uint32_t total = 0;       // 采样像素总数
  
  // 采样：从1/4高度到底部，横向去掉两侧各1/12，步长3列5行
  for (int y = h / 4; y < h; y += 5) {
    const uint16_t *row = pixels + y * w;
    for (int x = w / 12; x < w - w / 12; x += 3) {
      const PixelInfo p = decode_rgb565(row[x]);
      if (is_red_text(p)) {
        continue;  // 跳过红色文字
      }
      hist[p.luma >> 3]++;  // luma/8 归入对应直方图箱
      total++;
    }
  }
  
  if (total == 0) {
    return 0;
  }

  // —— Otsu算法：最大化类间方差 ——
  uint32_t sumAll = 0;
  for (int i = 0; i < 32; ++i) {
    sumAll += (uint32_t)i * hist[i];
  }
  
  uint32_t wB = 0;       // 背景（暗色）权重
  uint32_t sumB = 0;     // 背景亮度和
  float maxVar = -1.0f;  // 最大类间方差
  int bestBin = 9;       // 最佳阈值箱索引
  
  for (int i = 0; i < 32; ++i) {
    wB += hist[i];
    if (wB == 0) continue;
    
    const uint32_t wF = total - wB;  // 前景（亮色）权重
    if (wF == 0) break;
    
    sumB += (uint32_t)i * hist[i];
    const float mB = (float)sumB / wB;                    // 背景均值
    const float mF = (float)(sumAll - sumB) / wF;         // 前景均值
    const float between = (float)wB * (float)wF * (mB - mF) * (mB - mF);  // 类间方差
    
    if (between > maxVar) {
      maxVar = between;
      bestBin = i;
    }
  }

  // —— 合理性校验：判断是否真的有黑色赛道带 ——
  uint32_t darkCount = 0, darkSum = 0, brightCount = 0, brightSum = 0;
  for (int i = 0; i < 32; ++i) {
    if (i <= bestBin) {
      darkCount += hist[i];
      darkSum += (uint32_t)i * hist[i];
    } else {
      brightCount += hist[i];
      brightSum += (uint32_t)i * hist[i];
    }
  }
  
  const float darkMeanLuma = darkCount ? (float)(darkSum << 3) / darkCount : 255.0f;
  const float brightMeanLuma = brightCount ? (float)(brightSum << 3) / brightCount : 0.0f;
  const float contrast = brightMeanLuma - darkMeanLuma;  // 对比度
  const float darkShare = (float)darkCount / (float)total;  // 暗色像素占比
  
  // 三道门限：对比度足够、暗色够暗、暗色占比不超一半
  const bool hasBand = contrast >= 45.0f && darkMeanLuma <= 120.0f && darkShare <= 0.55f;
  if (!hasBand) {
    return 0;  // 无有效赛道带
  }

  // —— 阈值微调：不取Otsu中点，锚定在暗色均值上方 ——
  // 低对比度时Otsu中点偏高，会把灰色背景吞成"黑色"，破坏边缘检测
  // 改为：阈值 = 暗色均值 + 30%对比度，并硬上限不超过45%对比度位置
  float t = darkMeanLuma + 0.30f * contrast;
  const float hardCap = darkMeanLuma + 0.45f * contrast;
  if (t > hardCap) t = hardCap;
  
  int threshold = (int)lroundf(t);
  threshold = min(95, max(35, threshold));  // 绝对范围限制：35~95
  return (uint8_t)threshold;
}

// ============================================================================
// 单行边缘扫描
// ============================================================================

/**
 * @brief 单行赛道边缘检测结果
 */
struct RowEdge {
  bool found;     // 是否找到赛道
  int center;     // 赛道中心x坐标 = (左+右)/2
  int width;      // 赛道宽度 = 右-左
  bool leftHit;   // 左边缘是否为真实的黑→白跳变（非画面边界）
  bool rightHit;  // 右边缘是否为真实的黑→白跳变
};

/**
 * @brief 在指定扫描行上搜索黑色赛道带的左右边缘
 * 
 * 算法步骤：
 *   1. 锚定黑色：从种子点出发向两侧搜索最近的暗色像素作为锚点
 *   2. 向左遍历：从锚点向左走，直到离开黑色（带容差抗噪），得到左边缘
 *   3. 向右遍历：同理得到右边缘
 *   4. 中心计算：两边都有真实边缘取中点；仅一边有边缘则用预估带宽补全
 * 
 * @param frame         摄像头帧
 * @param y             扫描行y坐标
 * @param seed          种子x坐标（上一行中心作为初值）
 * @param threshold     二值化阈值
 * @param expectedWidth 预估赛道宽度（单边缺失时用于估算中心）
 * @return RowEdge 边缘检测结果
 */
static RowEdge scan_row_edges(const camera_fb_t *frame, int y, int seed,
                              uint8_t threshold, int expectedWidth) {
  const uint16_t *pixels = (const uint16_t *)frame->buf;
  const int w = frame->width;
  const uint16_t *row = pixels + y * w;
  const int xMin = 2;        // 扫描左边界（留2像素余量）
  const int xMax = w - 3;    // 扫描右边界
  const int tol = 2;         // 赛道内允许的连续非暗像素数（抗噪点）
  
  RowEdge e = {false, w / 2, 0, false, false};

  // —— 第一步：在种子附近找到一个暗色像素作为锚点 ——
  int anchor = -1;
  if (is_dark(row[constrain(seed, xMin, xMax)], threshold)) {
    anchor = constrain(seed, xMin, xMax);  // 种子本身就在黑色上
  } else {
    // 种子在白色上，向左右扩散搜索最近的暗色像素
    for (int d = 1; d < w / 2; ++d) {
      const int l = seed - d;
      const int r = seed + d;
      if (l >= xMin && is_dark(row[l], threshold)) { anchor = l; break; }
      if (r <= xMax && is_dark(row[r], threshold)) { anchor = r; break; }
    }
  }
  if (anchor < 0) {
    return e;  // 这一行完全没有黑色
  }

  // —— 第二步：向左搜索左边缘 ——
  int left = anchor;
  int miss = 0;
  for (int x = anchor; x >= xMin; --x) {
    if (is_dark(row[x], threshold)) {
      left = x;
      miss = 0;
    } else if (++miss > tol) {
      break;  // 连续tol个非暗像素，确认已离开赛道
    }
  }
  const bool leftHit = left > xMin;  // true=停在白色上（真实边缘），false=停在画面边界

  // —— 第三步：向右搜索右边缘 ——
  int right = anchor;
  miss = 0;
  for (int x = anchor; x <= xMax; ++x) {
    if (is_dark(row[x], threshold)) {
      right = x;
      miss = 0;
    } else if (++miss > tol) {
      break;
    }
  }
  const bool rightHit = right < xMax;

  int width = right - left + 1;

  // —— 第四步：根据边缘可信度计算中心 ——
  const int ew = expectedWidth > 4 ? expectedWidth : (w / 6);
  int center;
  
  if (leftHit && rightHit) {
    // 两边都是真实边缘：直接取中点
    center = (left + right) / 2;
  } else if (leftHit && !rightHit) {
    // 赛道从右侧移出画面：左边缘 + 半宽 = 中心
    center = left + ew / 2;
    width = ew;
  } else if (!leftHit && rightHit) {
    // 赛道从左侧移出画面：右边缘 - 半宽 = 中心
    center = right - ew / 2;
    width = ew;
  } else {
    // 两边都撞画面边界：赛道填满整行，信息量低
    center = (left + right) / 2;
  }

  e.found = true;
  e.center = constrain(center, 0, w - 1);
  e.width = width;
  e.leftHit = leftHit;
  e.rightHit = rightHit;
  return e;
}

// ============================================================================
// 主检测函数
// ============================================================================

/**
 * @brief 主循线检测函数
 * 
 * 对一帧图像执行完整的赛道检测：
 *   1. 计算二值化阈值
 *   2. 扫描12行（从近到远），逐行追踪赛道中心
 *   3. 最小二乘拟合计算航向角
 *   4. 曲率计算判断弯道类型
 *   5. 时间滤波平滑输出
 *   6. 丢线处理：短时丢线保持上次方向，超时归零
 * 
 * @param frame 摄像头帧
 * @return iic_send_data_t 检测结果（航向、偏移、类型、置信度）
 */
static iic_send_data_t detect_line(camera_fb_t *frame) {
  const int w = frame->width;
  const int h = frame->height;
  
  // 计算二值化阈值
  const uint8_t threshold = estimate_dark_threshold(frame);

  // —— 静态历史变量（跨帧保留） ——
  static bool haveHistory = false;      // 是否有历史数据
  static float headingFilt = 0.0f;      // 滤波后的航向角
  static float offsetFilt = 0.0f;       // 滤波后的偏移量
  static int lastCenter = -1;           // 上一帧近端中心
  static int lastWidth = 0;             // 上一帧赛道宽度
  static int lostFrames = 0;            // 连续丢线帧数
  static float lastGoodOffset = 0.0f;   // 最后有效偏移
  static float lastGoodHeading = 0.0f;  // 最后有效航向

  iic_send_data_t output = {0, 128, 0, 0};  // 默认输出（全零/居中）

  // —— 阈值为0：画面中无有效赛道（丢线） ——
  if (threshold == 0) {
    lostFrames++;
    lastCenter = -1;
    if (lostFrames > 25) {
      haveHistory = false;  // 丢线太久，重置历史
      return output;
    }
    // 短时丢线：保持上次方向，标记为类型3（急弯/丢失），置信度30
    output.center_x = (uint8_t)((int8_t)lroundf(lastGoodHeading));
    output.center_y = (uint8_t)constrain(128 + (int)lroundf(lastGoodOffset), 0, 255);
    output.detection_width = 3;
    output.detection_length = 30;
    return output;
  }

  // —— 扫描多行，从近端（底部）到远端（上部）追踪赛道 ——
  const int NROWS = 12;                   // 扫描行数
  const int yNear = h * 92 / 100;         // 近端行（靠近小车，92%高度）
  const int yFar = h * 25 / 100;          // 远端行（25%高度）
  
  int cx[NROWS];   // 每行中心x坐标
  int cy[NROWS];   // 每行y坐标
  int found = 0;   // 成功检测到赛道的行数
  
  int seed = (lastCenter >= 0) ? lastCenter : w / 2;  // 初始种子
  int expectedWidth = (lastWidth > 0) ? lastWidth : w / 6;  // 预估带宽
  int nearCenter = -1;  // 近端第一行的中心（用于偏移计算）
  int widthSum = 0;     // 带宽求和（用于平均）

#if LINE_DEBUG
  // 调试：每500ms打印一次诊断信息
  static uint32_t dbgLastMs = 0;
  const bool dbg = (millis() - dbgLastMs) >= 500;
  if (dbg) {
    dbgLastMs = millis();
    Serial.printf("=== thr=%d seed=%d ew=%d ===\r\n", threshold, seed, expectedWidth);
  }
#endif

  // 逐行扫描（从近到远）
  for (int i = 0; i < NROWS; ++i) {
    const int y = yNear + (yFar - yNear) * i / (NROWS - 1);
    const RowEdge e = scan_row_edges(frame, y, seed, threshold, expectedWidth);

#if LINE_DEBUG
    if (dbg) {
      Serial.printf("  row%2d y=%3d found=%d center=%3d width=%3d L=%d R=%d\r\n",
                    i, y, e.found ? 1 : 0, e.center, e.width,
                    e.leftHit ? 1 : 0, e.rightHit ? 1 : 0);
    }
#endif

    if (e.found) {
      cx[found] = e.center;
      cy[found] = y;
      seed = e.center;  // 下一行以当前行为种子
      
      // 两边都有真实边缘时，更新预估带宽（滑动平均）
      if (e.leftHit && e.rightHit) {
        expectedWidth = (expectedWidth + e.width) / 2;
        widthSum += e.width;
      }
      if (nearCenter < 0) {
        nearCenter = e.center;  // 记录近端第一行中心
      }
      found++;
    }
  }

#if LINE_DEBUG
  if (dbg) {
    Serial.printf("  --> found=%d/%d nearCenter=%d\r\n", found, NROWS, nearCenter);
  }
#endif

  // —— 丢线处理：所有行都没找到赛道 ——
  if (found == 0) {
    lostFrames++;
    lastCenter = -1;
    if (lostFrames > 25) {
      haveHistory = false;
      return output;
    }
    output.center_x = (uint8_t)((int8_t)lroundf(lastGoodHeading));
    output.center_y = (uint8_t)constrain(128 + (int)lroundf(lastGoodOffset), 0, 255);
    output.detection_width = 3;
    output.detection_length = 30;
    return output;
  }

  // 检测成功：重置丢线计数，更新历史
  lostFrames = 0;
  lastCenter = nearCenter;
  if (expectedWidth > 4) {
    lastWidth = expectedWidth;
  }

  // 横向偏移（像素）：近端中心 - 画面中心
  const int offsetPx = nearCenter - w / 2;

  // —— 航向角：最小二乘拟合行中心的斜率 ——
  float headingDeg = 0.0f;
  if (found >= 3) {
    float sy = 0, sx = 0, syy = 0, sxy = 0;
    for (int i = 0; i < found; ++i) {
      sy += cy[i];
      sx += cx[i];
      syy += (float)cy[i] * cy[i];
      sxy += (float)cy[i] * cx[i];
    }
    const float n = (float)found;
    const float denom = n * syy - sy * sy;
    if (fabsf(denom) > 1e-3f) {
      const float slope = (n * sxy - sy * sx) / denom;  // dx/dy（向下为y正方向）
      headingDeg = atan2f(-slope, 1.0f) * 57.29578f;    // 斜率转角度（度）
    }
  }
  headingDeg = constrain(headingDeg, -90.0f, 90.0f);

  // —— 曲率：中点偏离直线弦的距离 ——
  // 用近端和远端连线作为弦，中点偏离量表示弯道曲率
  float curvature = 0.0f;
  if (found >= 3) {
    const int mid = found / 2;
    const float chordMid = cx[0] + (float)(cx[found - 1] - cx[0]) *
                                       (float)(cy[mid] - cy[0]) /
                                       (float)max(1, cy[found - 1] - cy[0]);
    curvature = (float)cx[mid] - chordMid;  // 正=右弯，负=左弯
  }

  // —— 时间域指数滑动平均滤波（EMA） ——
  const float alpha = 0.4f;  // 滤波系数：新值权重40%，旧值60%
  static float curvFilt = 0.0f;
  
  if (!haveHistory) {
    // 首次检测：直接赋值
    headingFilt = headingDeg;
    offsetFilt = (float)offsetPx;
    curvFilt = curvature;
    haveHistory = true;
  } else {
    // 已有历史：指数平滑
    headingFilt = alpha * headingDeg + (1.0f - alpha) * headingFilt;
    offsetFilt = alpha * (float)offsetPx + (1.0f - alpha) * offsetFilt;
    curvFilt = alpha * curvature + (1.0f - alpha) * curvFilt;
  }

  // 保存最后有效结果（丢线时使用）
  lastGoodOffset = offsetFilt;
  lastGoodHeading = headingFilt;

  // —— 置信度计算：检测到的行数越多置信度越高 ——
  int confidence = 30 + found * 6;
  confidence = constrain(confidence, 0, 100);

  // —— 赛道类型分类 ——
  // 航向角稳定可靠，曲率噪声较大。
  // 直行时航向接近0，仅曲率噪声不足以升级类型；
  // 高级别类型需要航向和曲率同时支持，或单一信号极端值。
  const float absH = fabsf(headingFilt);
  const float absC = fabsf(curvFilt);
  
  uint8_t type = 0;  // 0=直行
  
  if (found < NROWS / 2) {
    type = 3;  // 检测行数太少 → 赛道即将移出画面，视为急弯
  } else if (absH > 42.0f || (absH > 28.0f && absC > 35.0f) || absC > 70.0f) {
    type = 3;  // 3级：掉头/急弯
  } else if (absH > 26.0f || (absH > 14.0f && absC > 18.0f) || absC > 45.0f) {
    type = 2;  // 2级：弯道
  } else if (absH > 12.0f || absC > 20.0f) {
    type = 1;  // 1级：微弯
  }

  // —— 类型迟滞：升级立即生效，降级需要连续4帧确认（防抖） ——
  static uint8_t typeStable = 0;
  static uint8_t typePendCount = 0;
  
  if (type >= typeStable) {
    typeStable = type;
    typePendCount = 0;
  } else if (++typePendCount >= 4) {
    typeStable = type;
    typePendCount = 0;
  }

  // 填充输出结构体
  output.center_x = (uint8_t)((int8_t)lroundf(headingFilt));
  output.center_y = (uint8_t)constrain(128 + (int)lroundf(offsetFilt), 0, 255);
  output.detection_width = typeStable;
  output.detection_length = (uint8_t)confidence;
  
  return output;
}

// ============================================================================
// 任务与注册接口
// ============================================================================

/**
 * @brief 循线检测任务主循环
 * 
 * FreeRTOS任务，持续从队列接收帧，调用detect_line处理，
 * 结果通过队列发送给I2C模块。同时周期性打印检测结果到串口。
 * 
 * @param arg 任务参数（未使用）
 */
static void task_process_handler(void *arg) {
  camera_fb_t *frame = NULL;
  
  while (true) {
    // 阻塞等待新一帧
    if (xQueueReceive(xQueueFrameI, &frame, portMAX_DELAY)) {
      
#if LINE_DEBUG
      // 调试模式：每2秒打印一次ASCII帧预览
      static uint32_t lastAsciiMs = 0;
      if (millis() - lastAsciiMs >= 2000) {
        lastAsciiMs = millis();
        print_ascii_frame(frame);
      }
#endif

      // 执行循线检测
      detect_result = detect_line(frame);

      // 每200ms打印一次检测结果到串口
      const uint32_t nowMs = millis();
      static uint32_t lastPrintMs = 0;
      if (nowMs - lastPrintMs >= 200) {
        lastPrintMs = nowMs;
        Serial.printf("line head:%d offset:%d type:%d conf:%d\r\n",
                      (int8_t)detect_result.center_x,
                      (int)detect_result.center_y - 128,
                      detect_result.detection_width,
                      detect_result.detection_length);
      }

      // 将结果写入输出队列（覆盖式写入，只保留最新）
      if (xQueueResultO) {
        xQueueOverwrite(xQueueResultO, &detect_result);
      }

      // 归还帧缓冲区（或释放）
      if (gReturnFB) {
        esp_camera_fb_return(frame);  // 归还给摄像头驱动复用
      } else {
        free(frame);                  // 手动释放
      }
    }
  }
}

/**
 * @brief 注册并启动循线检测模块
 * 
 * 保存队列句柄，创建FreeRTOS任务运行检测循环。
 * 任务绑定到Core 1，优先级5，栈大小6KB。
 * 
 * @param frame_i          输入帧队列
 * @param result_o         输出结果队列
 * @param camera_fb_return 是否归还帧缓冲
 */
void register_line_detection(const QueueHandle_t frame_i,
                             const QueueHandle_t result_o,
                             const bool camera_fb_return) {
  xQueueFrameI = frame_i;
  xQueueResultO = result_o;
  gReturnFB = camera_fb_return;
  
  // 创建任务：函数、名称、栈6KB、无参、优先级5、无句柄、Core 1
  xTaskCreatePinnedToCore(task_process_handler, TAG, 6 * 1024, NULL, 5, NULL, 1);
}
