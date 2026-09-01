#pragma once

#include <QString>

// 标定板与系统硬件参数配置
struct BoardConfig {
    QString type;           // 标定板类型 ("asymmetric" 非对称圆点)
    int rows;               // 圆点行数 (默认7)
    int cols;               // 圆点列数 (默认9)
    double squareSize;      // 圆点间距 (mm, 默认3.0)
    int groupCount;         // 标定采集组数 (默认20)
    int imageIndex;         // 白图在Flash中的索引 (用于投影仪标定找圆心)
    QString circleColor;    // 圆点颜色 "white" / "black"
    int projectorWidth;     // 投影仪分辨率宽 (DLP3010: 1280)
    int projectorHeight;    // 投影仪分辨率高 (DLP3010: 720)
    int cameraWidth;        // 相机分辨率宽 (默认1200)
    int cameraHeight;       // 相机分辨率高 (默认1600)
    double exposure;        // 相机曝光时间 (us, 默认10000)
    double gain;            // 相机增益 (dB, 默认8.0)
    int ledCurrent;         // 兼容旧单路亮度，默认等于绿色通道
    int ledCurrentRed;      // 投影仪 Red LED 电流/PWM (0-255)
    int ledCurrentGreen;    // 投影仪 Green LED 电流/PWM (0-255)
    int ledCurrentBlue;     // 投影仪 Blue LED 电流/PWM (0-255)
    double modThreshold;    // 调制强度阈值 (用于滤波无效相位点, 默认0.3)
    int stableDelayMs;      // 投影图案切换后稳定等待时间 (ms, 默认200)
    bool useStreamFrame;    // 是否使用连续流取帧采集 (默认false)
    bool grayscale;         // 灰度采集 (默认false=彩色)
    bool showAssistRoi;     // 是否在预览界面显示辅助框 (detection_roi.xml中的ROI)

    BoardConfig()
        : type("asymmetric"), rows(7), cols(9),
          squareSize(3.0), groupCount(20),
          imageIndex(24), circleColor("white"),
          //projectorWidth(912), projectorHeight(1140),     //DLP4500 大视场
          projectorWidth(1280), projectorHeight(720),       //DLP3010
          cameraWidth(1200), cameraHeight(1600),
          exposure(24000), gain(8.0),
          ledCurrent(150),
          ledCurrentRed(150), ledCurrentGreen(150), ledCurrentBlue(150),
          modThreshold(0.0), stableDelayMs(80), useStreamFrame(false), grayscale(false),
          showAssistRoi(false) {}
};
