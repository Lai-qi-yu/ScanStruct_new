#ifndef PROJECTOR_LINK_H
#define PROJECTOR_LINK_H

#include <QObject>
#include <QString>
#include <QTimer>
#include <QRecursiveMutex>
#include <atomic>
#include "dlpc347x/dlpc34xx.h"
#include "dlpc347x/dlpc_common.h"

// DLP3010 投影仪 I2C 封装
// 通过 DLPC347x API + Cypress USB-Serial I2C 桥接控制投影仪
class ProjectorLink : public QObject
{
    Q_OBJECT
public:
    explicit ProjectorLink(QObject *parent = nullptr);
    ~ProjectorLink();

    // === 连接管理 ===
    bool connectProjector();
    void disconnectProjector();
    bool isConnected() const { return m_connected.load(std::memory_order_relaxed); }
    void setLedCurrent(int current);
    bool readLedCurrents(int *red, int *green, int *blue);
    void setLedCurrents(int red, int green, int blue);
    bool applyLedCurrents(int red, int green, int blue);

    // === LUT 操作 (Pattern Order Table) ===
    bool loadPatternSequence(int groupCount);
    bool loadAllFlashImages(int totalPatternsToProject = 24);
    bool loadFlashPatternRange(int startIndex, int count);
    bool validateSequence();
    bool ensurePatternMode();
    int getFlashImageCount();
    int getLutMaxCapacity() const { return 64; }

    // === 投影控制 ===
    bool startProjection(int exposure_us, int period_us, bool continuous = false);
    void stopProjection();
    bool setTriggerMode(int mode);
    bool isProjecting() const { return m_projectorRunning; }

    bool projectSingleCycle(int exposure_us = 33000, int period_us = 50000);
    bool projectSinglePattern(int patternIndex, int exposure_us = 33000, int period_us = 100000);
    bool projectStep(int stepIndex, int exposure_us, int period_us);
    bool projectWhite(int flashIndex, int exposure_us = 50000, int period_us = 100000);

    // Video模式（通过 Splash Screen 切换显示Flash图片）
    bool prepareVideoMode();
    bool switchToFlashImage(int index);
    int  getCurrentImageIndex() const { return m_currentFlashImageIndex; }

    // === 固件烧录（图案数据烧写） ===
    bool buildFirmware(const QString &baseFirmwarePath,
                       const QStringList &bmpFiles,
                       const QString &outputFirmwarePath,
                       int compression = 5);
    bool uploadFirmware(const QString &firmwarePath);

signals:
    void logMessage(const QString &msg);
    void errorOccurred(const QString &error);
    void connectionChanged(bool connected);
    void burnProgress(int percent, const QString &stage);
    void burnLog(const QString &message);
    void burnFinished(bool success, const QString &message);

private:
    // 公共投影启动流程: 切换模式 → 配置POT → 启动
    bool setupAndStartProjection(int lutSize, int exposure_us, int period_us, bool repeat = false);

    // flash 操作辅助
    uint32_t flashErase(uint16_t dataType);
    uint32_t flashWrite(uint16_t dataType, uint16_t dataLength, uint8_t *data);

    // 固件烧录辅助
    bool waitForBootloaderReady(int timeoutMs = 10000);

    // Cypress 桥接完全重置：关闭 USB 句柄 → 重新打开 → 配置 I2C → 请求总线 → 验证通信
    // 用于 I2C 引擎状态腐化后简单的 relinquish/request 无法恢复的场景
    bool resetCypressBridge();

    std::atomic<bool> m_connected{false};
    int m_ledCurrent;
    int m_totalPatterns;
    bool m_projectorRunning;
    int  m_currentFlashImageIndex;
    mutable QRecursiveMutex m_usbMutex;
    int m_flashImageCount;
    bool m_patternModeReady{false};
    int m_imageSwitchCount{0};
};

#endif // PROJECTOR_LINK_H