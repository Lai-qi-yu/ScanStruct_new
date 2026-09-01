// DLP3010 投影仪连接 - DLPC3470 via Cypress USB-Serial I2C 桥接
// 从 DLPC350 (DLP4500) USB HID 迁移至 DLPC34XX (DLP3010) I2C

#include "projLink.h"
#include "dlpc347x/cypress_i2c.h"
#include "dlpc347x/dlpc_common_private.h"
#include "dlpc347x/dlpc347x_internal_patterns.h"
#include <QByteArray>
#include <QDebug>
#include <QThread>
#include <QFile>
#include <QFileInfo>
#include <QTextStream>
#include <QSettings>
#include <QImage>
#include <algorithm>
#include <vector>

// ============================================================================
// I2C 通信层 - DLPC_COMMON 回调实现
// ============================================================================

#define MAX_WRITE_CMD_PAYLOAD   (1024 + 8)
#define MAX_READ_CMD_PAYLOAD    (256 + 8)

static uint8_t s_WriteBuffer[MAX_WRITE_CMD_PAYLOAD];
static uint8_t s_ReadBuffer[MAX_READ_CMD_PAYLOAD];

// I2C 错误追踪：callbacks 设置标志，switchToFlashImage 执行恢复
static std::atomic<int>  g_i2cErrorCount{0};
static std::atomic<bool> g_i2cNeedsRecovery{false};

static thread_local QByteArray *g_patternDataOutput = nullptr;

static void AppendPatternData(uint8_t length, uint8_t *data)
{
    if (g_patternDataOutput && data && length > 0) {
        g_patternDataOutput->append(reinterpret_cast<const char *>(data), length);
    }
}

static uint32_t ReadLe32(const QByteArray &data, int offset)
{
    if (offset < 0 || offset + 4 > data.size()) return 0;
    const auto *p = reinterpret_cast<const uint8_t *>(data.constData() + offset);
    return static_cast<uint32_t>(p[0])
         | (static_cast<uint32_t>(p[1]) << 8)
         | (static_cast<uint32_t>(p[2]) << 16)
         | (static_cast<uint32_t>(p[3]) << 24);
}

static int PatternCountFromDataBlock(const QByteArray &data)
{
    // PatternBlockHeader_s: "PATN", setsStart, setsSize, potStart, potSize.
    if (data.size() < 20 || data.left(4) != "PATN") return 0;

    const uint32_t setsStart = ReadLe32(data, 4);
    if (setsStart + 4 > static_cast<uint32_t>(data.size())) return 0;

    const uint32_t setCount = ReadLe32(data, static_cast<int>(setsStart));
    if (setCount == 0 || setCount > 64
        || setsStart + 4 + setCount * 4 > static_cast<uint32_t>(data.size())) {
        return 0;
    }

    int patternCount = 0;
    for (uint32_t i = 0; i < setCount; ++i) {
        const uint32_t setOffset = ReadLe32(data, static_cast<int>(setsStart + 4 + i * 4));
        if (setOffset + 8 > static_cast<uint32_t>(data.size())) return 0;
        patternCount += static_cast<uint8_t>(data.at(static_cast<int>(setOffset)));
    }
    return patternCount;
}

static uint32_t WriteI2CCallback(uint16_t WriteLength, uint8_t* WriteBuffer,
    DLPC_COMMON_CommandProtocolData_s* ProtocolData)
{
    Q_UNUSED(ProtocolData);
    CYPRESS_I2C_WriteI2C(WriteLength, WriteBuffer);
    // CypressI2cTransfer 匹配 TI 官方行为：超时后复位 I2C 引擎但仍返回 true，
    // 因此需要检查实际传输状态来判断命令是否真正送达控制器
    int32_t status = CYPRESS_I2C_GetLastTransferStatus();
    if (status != 0) {  // 0 == CY_SUCCESS
        qDebug().nospace() << "[投影仪 I2C] 写命令失败: Cypress状态="
                           << status
                           << "（" << CYPRESS_I2C_GetTransferStatusText(status) << "）"
                           << ", 命令=" << QByteArray(reinterpret_cast<const char*>(WriteBuffer), WriteLength).toHex(' ');
        g_i2cErrorCount++;
        g_i2cNeedsRecovery = true;
        return FAIL;
    }
    return DLPC_SUCCESS;
}

static uint32_t ReadI2CCallback(uint16_t WriteLength, uint8_t* WriteBuffer,
    uint16_t ReadLength, uint8_t* ReadBuffer,
    DLPC_COMMON_CommandProtocolData_s* ProtocolData)
{
    Q_UNUSED(ProtocolData);
    CYPRESS_I2C_WriteThenRead(WriteLength, WriteBuffer, ReadLength, ReadBuffer);
    // 同 WriteI2CCallback：检查实际 I2C 传输状态
    int32_t status = CYPRESS_I2C_GetLastTransferStatus();
    if (status != 0) {  // 0 == CY_SUCCESS
        qDebug().nospace() << "[投影仪 I2C] "
                           << (CYPRESS_I2C_GetLastTransferPhase() == 1 ? "写请求" : "读响应")
                           << "失败: Cypress状态=" << status
                           << "（" << CYPRESS_I2C_GetTransferStatusText(status) << "）"
                           << ", 命令=" << QByteArray(reinterpret_cast<const char*>(WriteBuffer), WriteLength).toHex(' ')
                           << ", 期望读取=" << ReadLength << " 字节";
        g_i2cErrorCount++;
        g_i2cNeedsRecovery = true;
        return FAIL;
    }
    ProtocolData->BytesRead = ReadLength;
    return DLPC_SUCCESS;
}

// ============================================================================
// 构造/析构
// ============================================================================

ProjectorLink::ProjectorLink(QObject *parent)
    : QObject(parent)
    , m_connected(false)
    , m_ledCurrent(150)
    , m_totalPatterns(0)
    , m_projectorRunning(false)
    , m_currentFlashImageIndex(0)
    , m_flashImageCount(0)
{
}

ProjectorLink::~ProjectorLink()
{
    if (m_connected) {
        stopProjection();
        disconnectProjector();
    }
}

// ============================================================================
// 连接管理
// ============================================================================

bool ProjectorLink::connectProjector()
{
    QMutexLocker locker(&m_usbMutex);
    if (m_connected) {
        emit logMessage("投影仪已经连接");
        return true;
    }

    m_patternModeReady = false;
    m_imageSwitchCount = 0;
    g_i2cErrorCount = 0;
    g_i2cNeedsRecovery = false;

    // 初始化命令层（设置读写缓冲和I2C回调）
    DLPC_COMMON_InitCommandLibrary(s_WriteBuffer, sizeof(s_WriteBuffer),
                                   s_ReadBuffer, sizeof(s_ReadBuffer),
                                   WriteI2CCallback, ReadI2CCallback);

    // 连接 Cypress USB-Serial I2C 桥接
    if (!CYPRESS_I2C_ConnectToCyI2C()) {
        qDebug() << "[投影仪诊断] 连接失败详情:" << CYPRESS_I2C_GetLastConnectError();
        emit errorOccurred(QString("无法连接投影仪: %1").arg(CYPRESS_I2C_GetLastConnectError()));
        return false;
    }
    if (!CYPRESS_I2C_RequestI2CBusAccess()) {
        CYPRESS_I2C_Disconnect();
        qDebug() << "[投影仪诊断] I2C总线访问失败";
        emit errorOccurred("I2C总线访问失败，请检查EVM板GPIO连接");
        return false;
    }

    // === 读取当前操作模式（带重试 + 升级恢复） ===
    // 第一次失败：简单 relinquish/request 恢复（可能是时序问题）
    // 第二次起：resetCypressBridge 完全重置（处理 DLPC3470 I2C 卡死）
    DLPC34XX_OperatingMode_e mode = DLPC34XX_OM_SPLASH_SCREEN;
    uint32_t ret = DLPC_SUCCESS;

    for (int attempt = 0; attempt < 3; attempt++) {
        QThread::msleep(150);
        ret = DLPC34XX_ReadOperatingModeSelect(&mode);
        qDebug() << "[诊断] DLPC34XX_ReadOperatingModeSelect ret=" << ret << "mode=" << mode
                 << "addr=0x" << Qt::hex << CYPRESS_I2C_GetSlaveAddress() << "attempt=" << attempt;
        if (ret == DLPC_SUCCESS) break;

        if (attempt == 0) {
            // 第一次重试：轻量 I2C 恢复
            qDebug() << "[诊断] 第一次失败，尝试简单 I2C 恢复";
            CYPRESS_I2C_RelinquishI2CBusAccess();
            QThread::msleep(100);
            CYPRESS_I2C_RequestI2CBusAccess();
        } else {
            // 后续重试：完全重置 Cypress 桥接（关闭+重开USB）
            qDebug() << "[诊断] 第" << (attempt + 1) << "次失败，执行 Cypress 桥接完全重置";
            if (!resetCypressBridge()) {
                qDebug() << "[诊断] Cypress 桥接完全重置后仍无响应";
            }
        }
    }

    if (ret != DLPC_SUCCESS) {
        qDebug() << "[诊断] 默认地址 0x1B 重试 3 次均失败，尝试备用地址 0x1D...";
        // 切换备用地址前先完全重置
        if (!resetCypressBridge()) {
            qDebug() << "[诊断] 备用地址前 Cypress 重置失败";
        }
        CYPRESS_I2C_SetSlaveAddress(0x3A >> 1);
        QThread::msleep(150);
        ret = DLPC34XX_ReadOperatingModeSelect(&mode);
        qDebug() << "[诊断] 备用地址 ret=" << ret << "mode=" << mode;
        if (ret != DLPC_SUCCESS) {
            CYPRESS_I2C_RelinquishI2CBusAccess();
            CYPRESS_I2C_Disconnect();
            emit errorOccurred(QString("读取投影仪模式失败（通信返回码 %1）- 两个I2C地址(0x1B/0x1D)均无应答，"
                                       "DLPC3470 I2C可能卡死，请拔插DLP板USB线/电源后重试").arg(ret));
            return false;
        }
    }

    QThread::msleep(30);  // 命令间隔

    // === 如果在 Pattern 模式，停止并切换到 Splash 模式 ===
    if (mode == DLPC34XX_OM_SENS_INTERNAL_PATTERN || mode == DLPC34XX_OM_SENS_SPLASH_PATTERN) {
        // 写命令需要 DLPC3470 异步处理，给足延时
        ret = DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_STOP, 0);
        qDebug() << "[诊断] WriteInternalPatternControl(STOP) ret=" << ret;
        QThread::msleep(150);  // 等待 DLPC3470 处理停止命令

        ret = DLPC34XX_WriteOperatingModeSelect(DLPC34XX_OM_SPLASH_SCREEN);
        qDebug() << "[诊断] WriteOperatingModeSelect(SPLASH) ret=" << ret;
        QThread::msleep(200);  // 模式切换需要较长时间

        // 验证模式切换是否成功
        QThread::msleep(30);
        DLPC34XX_OperatingMode_e verifyMode;
        if (DLPC34XX_ReadOperatingModeSelect(&verifyMode) == DLPC_SUCCESS) {
            qDebug() << "[诊断] 模式切换验证: mode=" << verifyMode;
        }
    }

    QThread::msleep(30);  // 命令间隔

    // === 读取短状态确认初始化完成 ===
    DLPC34XX_ShortStatus_s shortStatus;
    ret = DLPC34XX_ReadShortStatus(&shortStatus);
    if (ret != DLPC_SUCCESS) {
        CYPRESS_I2C_RelinquishI2CBusAccess();
        CYPRESS_I2C_Disconnect();
        emit errorOccurred("读取投影仪状态失败");
        return false;
    }
    qDebug() << "[诊断] SystemInit=" << shortStatus.SystemInitialized
             << "App=" << shortStatus.Application;

    QThread::msleep(30);  // 命令间隔

    // === 读取控制器设备ID ===
    DLPC34XX_ControllerDeviceId_e devId;
    DLPC34XX_ReadControllerDeviceId(&devId);
    qDebug() << "[诊断] ControllerDeviceId=" << devId;

    QThread::msleep(30);  // 命令间隔

    // === 加载第一个 Splash 图像（仅在非 Splash 模式下需要） ===
    if (mode != DLPC34XX_OM_SPLASH_SCREEN) {
        DLPC34XX_WriteSplashScreenSelect(0);
        QThread::msleep(30);
        DLPC34XX_WriteSplashScreenExecute();
        QThread::msleep(300);  // Flash 读取需要时间
    }
    m_currentFlashImageIndex = 0;

    QThread::msleep(30);  // 命令间隔

    // === 获取 Flash 图片数量 ===
    // 不再扫描 Splash Header！DLPC3470 对不存在的 Splash 索引不返回 SizeInBytes=0，
    // 而是直接不响应 I2C，导致 I2C 外设永久卡死（连 USB close/reopen 都无法恢复，
    // 只有物理断电才行）。改为从 QSettings 读取上次烧录保存的数量。
    {
        QSettings settings("ScanStruct", "ProjectorLink");
        m_flashImageCount = settings.value("flashImageCount", 25).toInt();
    }
    qDebug() << "[诊断] Flash图片数量(从设置读取):" << m_flashImageCount;

    // === I2C 总线恢复 ===
    // 连接阶段的所有 I2C 命令完成后，做一次简单的总线恢复确保稳定。
    QThread::msleep(200);
    CYPRESS_I2C_RelinquishI2CBusAccess();
    QThread::msleep(100);
    CYPRESS_I2C_RequestI2CBusAccess();
    QThread::msleep(50);

    // 恢复后验证通信
    DLPC34XX_ShortStatus_s postRecoveryStatus;
    if (DLPC34XX_ReadShortStatus(&postRecoveryStatus) == DLPC_SUCCESS) {
        qDebug() << "[诊断] 连接后总线恢复验证通过";
    } else {
        qDebug() << "[诊断] 连接后总线恢复验证失败 - 后续操作可能不稳定";
    }

    m_connected = true;
    emit logMessage("投影仪连接成功（DLPC3470 / DLP3010 via I2C）");
    emit connectionChanged(true);
    return true;
}

void ProjectorLink::disconnectProjector()
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) return;

    stopProjection();
    CYPRESS_I2C_RelinquishI2CBusAccess();
    CYPRESS_I2C_Disconnect();

    m_connected = false;
    m_patternModeReady = false;
    m_imageSwitchCount = 0;
    emit logMessage("投影仪已断开连接");
    emit connectionChanged(false);
}

// ============================================================================
// LED 电流控制
// ============================================================================

void ProjectorLink::setLedCurrent(int current)
{
    const int value = qBound(0, current, 255);
    setLedCurrents(value, value, value);
}

bool ProjectorLink::readLedCurrents(int *red, int *green, int *blue)
{
    QMutexLocker locker(&m_usbMutex);
    if (!red || !green || !blue) return false;
    if (!m_connected) {
        qDebug() << "[诊断] readLedCurrents 失败: 投影仪未连接";
        return false;
    }

    uint16_t r = 0, g = 0, b = 0;
    uint32_t ret = DLPC34XX_ReadRgbLedCurrent(&r, &g, &b);
    qDebug() << "[诊断] DLPC34XX_ReadRgbLedCurrent ret=" << ret
             << "red=" << r << "green=" << g << "blue=" << b;
    if (ret != DLPC_SUCCESS) return false;

    // DLPC34XX LED 电流值直接映射（无 PWM 极性反转）
    *red = r;
    *green = g;
    *blue = b;
    m_ledCurrent = *green;
    return true;
}

void ProjectorLink::setLedCurrents(int red, int green, int blue)
{
    QMutexLocker locker(&m_usbMutex);
    const int r = qBound(0, red, 255);
    const int g = qBound(0, green, 255);
    const int b = qBound(0, blue, 255);
    m_ledCurrent = g;

    qDebug() << "[诊断] setLedCurrents red=" << r << "green=" << g << "blue=" << b
             << "m_connected=" << m_connected;

    if (!m_connected) {
        emit logMessage(QString("LED亮度值已暂存: R=%1 G=%2 B=%3").arg(r).arg(g).arg(b));
        return;
    }

    uint32_t ret = DLPC34XX_WriteRgbLedCurrent(
        static_cast<uint16_t>(r), static_cast<uint16_t>(g), static_cast<uint16_t>(b));
    qDebug() << "[诊断] DLPC34XX_WriteRgbLedCurrent ret=" << ret;
    if (ret == DLPC_SUCCESS)
        emit logMessage(QString("LED亮度已设置为 R=%1 G=%2 B=%3").arg(r).arg(g).arg(b));
    else
        emit errorOccurred(QString("LED亮度设置失败 (R=%1, G=%2, B=%3, ret=%4)")
                           .arg(r).arg(g).arg(b).arg(ret));
}

bool ProjectorLink::applyLedCurrents(int red, int green, int blue)
{
    QMutexLocker locker(&m_usbMutex);
    const int r = qBound(0, red, 255);
    const int g = qBound(0, green, 255);
    const int b = qBound(0, blue, 255);
    m_ledCurrent = g;

    qDebug() << "[诊断] applyLedCurrents red=" << r << "green=" << g << "blue=" << b
             << "m_connected=" << m_connected;

    if (!m_connected) {
        emit logMessage(QString("LED亮度值已暂存: R=%1 G=%2 B=%3").arg(r).arg(g).arg(b));
        return false;
    }

    // 设置 LED 控制为手动模式并设置电流（可在任何模式下操作，不切换模式）
    QThread::msleep(30);
    DLPC34XX_WriteLedOutputControlMethod(DLPC34XX_LCM_MANUAL);

    QThread::msleep(30);

    // DLPC34XX LED 电流值直接映射（无 PWM 极性反转，与 DLP4500 不同）
    uint32_t ret = DLPC34XX_WriteRgbLedCurrent(
        static_cast<uint16_t>(r), static_cast<uint16_t>(g), static_cast<uint16_t>(b));
    qDebug() << "[诊断] DLPC34XX_WriteRgbLedCurrent ret=" << ret;
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("LED亮度设置失败 (R=%1, G=%2, B=%3, ret=%4)")
                           .arg(r).arg(g).arg(b).arg(ret));
        return false;
    }

    QThread::msleep(30);

    const bool redEnabled = (r > 0);
    const bool greenEnabled = (g > 0);
    const bool blueEnabled = (b > 0);
    ret = DLPC34XX_WriteRgbLedEnable(redEnabled, greenEnabled, blueEnabled);
    qDebug() << "[诊断] DLPC34XX_WriteRgbLedEnable ret=" << ret;
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("LED使能设置失败 (ret=%1)").arg(ret));
        return false;
    }

    // 读回验证
    uint16_t readRed = 0, readGreen = 0, readBlue = 0;
    bool rEn = false, gEn = false, bEn = false;
    DLPC34XX_ReadRgbLedCurrent(&readRed, &readGreen, &readBlue);
    DLPC34XX_ReadRgbLedEnable(&rEn, &gEn, &bEn);
    qDebug() << "[诊断] applyLedCurrents 读回 LED:"
             << "R=" << readRed << "G=" << readGreen << "B=" << readBlue
             << "rEn=" << rEn << "gEn=" << gEn << "bEn=" << bEn;

    emit logMessage(QString("LED亮度已应用到投影仪 R=%1 G=%2 B=%3").arg(r).arg(g).arg(b));
    return true;
}

// ============================================================================
// Pattern Order Table 操作 (替代 DLPC350 的 LUT)
// ============================================================================

bool ProjectorLink::loadPatternSequence(int groupCount)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接，无法加载图案");
        return false;
    }

    stopProjection();

    const int patternsPerGroup = 19;
    m_totalPatterns = groupCount * patternsPerGroup;

    emit logMessage(QString("正在加载 %1 个图案到 Pattern Order Table（共%2组）...")
                   .arg(m_totalPatterns).arg(groupCount));

    // 写入 Pattern Order Table 条目
    for (int i = 0; i < m_totalPatterns; ++i) {
        DLPC34XX_PatternOrderTableEntry_s entry;
        memset(&entry, 0, sizeof(entry));
        const int flashIndex = i % qMax(1, m_flashImageCount);
        entry.PatSetIndex = static_cast<uint8_t>(flashIndex);
        entry.NumberOfPatternsToDisplay = 1;
        entry.RedIlluminator = DLPC34XX_IE_ENABLE;
        entry.GreenIlluminator = DLPC34XX_IE_ENABLE;
        entry.BlueIlluminator = DLPC34XX_IE_ENABLE;
        entry.IlluminationTime = 33000;
        entry.PreIlluminationDarkTime = 0;
        entry.PostIlluminationDarkTime = 17000;
        entry.PatternEntryIndex = 0;

        DLPC34XX_WriteControl_e wc = (i == 0) ? DLPC34XX_WC_START : DLPC34XX_WC_CONTINUE;
        uint32_t ret = DLPC34XX_WritePatternOrderTableEntry(wc, &entry);
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("添加 Pattern Order Table 条目失败（索引%1, ret=%2）").arg(i).arg(ret));
            return false;
        }
    }

    emit logMessage(QString("已加载 %1 个图案到 Pattern Order Table").arg(m_totalPatterns));
    return true;
}

bool ProjectorLink::loadAllFlashImages(int totalPatternsToProject)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    stopProjection();

    int flashCount = m_flashImageCount;
    if (flashCount <= 0) {
        emit errorOccurred("Flash中无图片，无法加载");
        return false;
    }

    m_totalPatterns = qMin(totalPatternsToProject, flashCount);
    if (m_totalPatterns <= 0)
        m_totalPatterns = qMin(24, flashCount);

    emit logMessage(QString("正在加载 %1 个图案...").arg(m_totalPatterns));

    // 写入 Pattern Order Table 条目（每个 flash 图像一个条目）
    for (int i = 0; i < m_totalPatterns; ++i) {
        DLPC34XX_PatternOrderTableEntry_s entry;
        memset(&entry, 0, sizeof(entry));
        entry.PatSetIndex = static_cast<uint8_t>(i);
        entry.NumberOfPatternsToDisplay = 1;
        entry.RedIlluminator = DLPC34XX_IE_ENABLE;
        entry.GreenIlluminator = DLPC34XX_IE_ENABLE;
        entry.BlueIlluminator = DLPC34XX_IE_ENABLE;
        entry.IlluminationTime = 33000;
        entry.PreIlluminationDarkTime = 0;
        entry.PostIlluminationDarkTime = 17000;
        entry.PatternEntryIndex = 0;

        DLPC34XX_WriteControl_e wc = (i == 0) ? DLPC34XX_WC_START : DLPC34XX_WC_CONTINUE;
        uint32_t ret = DLPC34XX_WritePatternOrderTableEntry(wc, &entry);
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("加载图案失败（索引%1, ret=%2）").arg(i).arg(ret));
            return false;
        }
    }

    emit logMessage(QString("已加载 %1 个图案").arg(m_totalPatterns));
    return true;
}

bool ProjectorLink::loadFlashPatternRange(int startIndex, int count)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    stopProjection();

    int flashCount = m_flashImageCount;
    if (flashCount <= 0) {
        emit errorOccurred("Flash中无图片");
        return false;
    }

    m_totalPatterns = count;

    for (int i = 0; i < count; ++i) {
        int flashIndex = (startIndex + i) % flashCount;

        DLPC34XX_PatternOrderTableEntry_s entry;
        memset(&entry, 0, sizeof(entry));
        entry.PatSetIndex = static_cast<uint8_t>(flashIndex);
        entry.NumberOfPatternsToDisplay = 1;
        entry.RedIlluminator = DLPC34XX_IE_ENABLE;
        entry.GreenIlluminator = DLPC34XX_IE_ENABLE;
        entry.BlueIlluminator = DLPC34XX_IE_ENABLE;
        entry.IlluminationTime = 33000;
        entry.PreIlluminationDarkTime = 0;
        entry.PostIlluminationDarkTime = 17000;
        entry.PatternEntryIndex = 0;

        DLPC34XX_WriteControl_e wc = (i == 0) ? DLPC34XX_WC_START : DLPC34XX_WC_CONTINUE;
        uint32_t ret = DLPC34XX_WritePatternOrderTableEntry(wc, &entry);
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("加载图案范围失败（索引%1, ret=%2）").arg(i).arg(ret));
            return false;
        }
    }

    return true;
}

bool ProjectorLink::validateSequence()
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) return false;

    // DLPC34XX 使用 ReadInternalPatternStatus 检查序列状态
    DLPC34XX_InternalPatternStatus_s status;
    uint32_t ret = DLPC34XX_ReadInternalPatternStatus(&status);
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred("读取内部图案状态失败");
        return false;
    }

    qDebug() << "[诊断] PatternStatus: ready=" << status.PatternReadyStatus
             << "numEntries=" << (int)status.NumPatOrderTableEntries;

    return true;
}

bool ProjectorLink::ensurePatternMode()
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) return false;

    DLPC34XX_OperatingMode_e currentMode;
    if (DLPC34XX_ReadOperatingModeSelect(&currentMode) != DLPC_SUCCESS) {
        emit errorOccurred("获取当前模式失败");
        return false;
    }

    if (currentMode != DLPC34XX_OM_SENS_INTERNAL_PATTERN) {
        if (DLPC34XX_WriteOperatingModeSelect(DLPC34XX_OM_SENS_INTERNAL_PATTERN) != DLPC_SUCCESS) {
            emit errorOccurred("切换到 Pattern 模式失败");
            return false;
        }
        QThread::msleep(100);

        // 确认模式已切换
        DLPC34XX_ReadOperatingModeSelect(&currentMode);
        if (currentMode != DLPC34XX_OM_SENS_INTERNAL_PATTERN) {
            emit errorOccurred("模式切换未完成");
            return false;
        }
    }

    return true;
}

int ProjectorLink::getFlashImageCount()
{
    QMutexLocker locker(&m_usbMutex);
    return m_flashImageCount;
}

// ============================================================================
// 投影控制
// ============================================================================

bool ProjectorLink::startProjection(int exposure_us, int period_us, bool continuous)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    if (m_totalPatterns == 0) {
        emit errorOccurred("没有加载图案，请先调用 loadAllFlashImages");
        return false;
    }

    return setupAndStartProjection(m_totalPatterns, exposure_us, period_us, continuous);
}

void ProjectorLink::stopProjection()
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_projectorRunning) return;

    // 检查当前模式，仅在 Pattern 模式下才需要发送 STOP 命令
    DLPC34XX_OperatingMode_e mode;
    if (DLPC34XX_ReadOperatingModeSelect(&mode) == DLPC_SUCCESS
        && (mode == DLPC34XX_OM_SENS_INTERNAL_PATTERN || mode == DLPC34XX_OM_SENS_SPLASH_PATTERN))
    {
        DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_STOP, 0);
    }

    // 确认已停止
    int retry = 0;
    while (retry < 5) {
        DLPC34XX_InternalPatternStatus_s status;
        if (DLPC34XX_ReadInternalPatternStatus(&status) == DLPC_SUCCESS) {
            if (status.PatternReadyStatus == DLPC34XX_PRS_NOT_READY)
                break;
        }
        QThread::msleep(100);
        retry++;
    }

    m_projectorRunning = false;
    emit logMessage("投影已停止");
}

bool ProjectorLink::setTriggerMode(int mode)
{
    QMutexLocker locker(&m_usbMutex);
    // DLPC34XX: mode 0=internally generated trigger, 1=external trigger
    // 使用 PatternConfiguration 中的触发设置
    DLPC34XX_PatternConfiguration_s config;
    memset(&config, 0, sizeof(config));
    config.SequenceType = DLPC34XX_ST_ONE_BIT_MONO;
    config.NumberOfPatterns = m_totalPatterns > 0 ? m_totalPatterns : 1;
    config.RedIlluminator = DLPC34XX_IE_ENABLE;
    config.GreenIlluminator = DLPC34XX_IE_ENABLE;
    config.BlueIlluminator = DLPC34XX_IE_ENABLE;
    config.IlluminationTime = 33000;
    config.PreIlluminationDarkTime = 0;
    config.PostIlluminationDarkTime = 17000;

    uint32_t ret = DLPC34XX_WritePatternConfiguration(&config);
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("设置触发模式失败（mode=%1, ret=%2）").arg(mode).arg(ret));
        return false;
    }

    emit logMessage(QString("触发模式已设置为%1").arg(mode));
    return true;
}

// 公共投影启动流程: 切换模式 -> 配置 -> 写POT -> 启动
bool ProjectorLink::setupAndStartProjection(int lutSize, int exposure_us, int period_us, bool repeat)
{
    QMutexLocker locker(&m_usbMutex);

    if (!ensurePatternMode())
        return false;

    // 计算 dark time
    uint32_t illuminationTime = exposure_us;
    uint32_t darkTime = 0;
    if (period_us > exposure_us) {
        darkTime = (period_us - exposure_us) / 2;
    }

    // 配置 Pattern Configuration
    DLPC34XX_PatternConfiguration_s config;
    memset(&config, 0, sizeof(config));
    config.SequenceType = DLPC34XX_ST_EIGHT_BIT_MONO;
    config.NumberOfPatterns = lutSize;
    config.RedIlluminator = DLPC34XX_IE_ENABLE;
    config.GreenIlluminator = DLPC34XX_IE_ENABLE;
    config.BlueIlluminator = DLPC34XX_IE_ENABLE;
    config.IlluminationTime = illuminationTime;
    config.PreIlluminationDarkTime = darkTime;
    config.PostIlluminationDarkTime = darkTime;

    uint32_t ret = DLPC34XX_WritePatternConfiguration(&config);
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("设置 Pattern 配置失败 (ret=%1)").arg(ret));
        return false;
    }

    // 验证曝光时间
    DLPC34XX_ValidateExposureTime_s validate;
    ret = DLPC34XX_ReadValidateExposureTime(DLPC34XX_PM_INTERNAL,
        DLPC34XX_ST_EIGHT_BIT_MONO, illuminationTime, &validate);
    if (ret != DLPC_SUCCESS || validate.ExposureTimeSupported != DLPC34XX_ETS_YES) {
        qDebug() << "[诊断] 曝光时间验证: ret=" << ret
                 << "supported=" << validate.ExposureTimeSupported
                 << "minExp=" << validate.MinimumExposureTime;
        emit errorOccurred(QString("曝光时间 %1μs 不被支持").arg(exposure_us));
        return false;
    }

    // 启动投影
    // TI DLPC347x 官方示例使用 0xFF 持续重复；0 会立即结束序列。
    uint8_t repeatCount = repeat ? 0xFF : 1;
    ret = DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_START, repeatCount);
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("启动投影失败 (ret=%1)").arg(ret));
        return false;
    }

    m_projectorRunning = true;
    return true;
}

bool ProjectorLink::projectSingleCycle(int exposure_us, int period_us)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    if (m_totalPatterns == 0) {
        emit errorOccurred("请先加载图案序列");
        return false;
    }

    if (exposure_us != period_us && (period_us - exposure_us) <= 230) {
        emit errorOccurred(QString("曝光/周期设置无效: 差值必须>230μs。当前: 曝光=%1μs, 周期=%2μs")
                           .arg(exposure_us).arg(period_us));
        return false;
    }

    qDebug() << "[投影仪] projectSingleCycle: patterns=" << m_totalPatterns
             << "exp=" << exposure_us << "period=" << period_us;

    stopProjection();
    QThread::msleep(50);

    if (!ensurePatternMode())
        return false;

    if (!setupAndStartProjection(m_totalPatterns, exposure_us, period_us, false))
        return false;

    emit logMessage(QString("投影已启动: %1张图, 曝光=%2μs, 周期=%3μs")
                   .arg(m_totalPatterns).arg(exposure_us).arg(period_us));
    return true;
}

bool ProjectorLink::projectSinglePattern(int patternIndex, int exposure_us, int period_us)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    if (patternIndex < 0 || patternIndex >= m_totalPatterns) {
        emit errorOccurred(QString("纹理索引越界 %1/%2").arg(patternIndex).arg(m_totalPatterns));
        return false;
    }

    stopProjection();
    QThread::msleep(30);

    if (!ensurePatternMode())
        return false;

    // 写入单条 Pattern Order Table 条目
    DLPC34XX_PatternOrderTableEntry_s entry;
    memset(&entry, 0, sizeof(entry));
    const int flashIndex = patternIndex % qMax(1, m_flashImageCount);
    entry.PatSetIndex = static_cast<uint8_t>(flashIndex);
    entry.NumberOfPatternsToDisplay = 1;
    entry.RedIlluminator = DLPC34XX_IE_ENABLE;
    entry.GreenIlluminator = DLPC34XX_IE_ENABLE;
    entry.BlueIlluminator = DLPC34XX_IE_ENABLE;
    entry.IlluminationTime = exposure_us;
    entry.PreIlluminationDarkTime = (period_us > exposure_us) ? (period_us - exposure_us) / 2 : 0;
    entry.PostIlluminationDarkTime = (period_us > exposure_us) ? (period_us - exposure_us) / 2 : 0;
    entry.PatternEntryIndex = 0;

    uint32_t ret = DLPC34XX_WritePatternOrderTableEntry(DLPC34XX_WC_START, &entry);
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred("单条纹投影：写入 POT 失败");
        return false;
    }

    if (!setupAndStartProjection(1, exposure_us, period_us, false))
        return false;

    emit logMessage(QString("单条纹投影已启动，纹理索引=%1").arg(patternIndex));
    return true;
}

bool ProjectorLink::projectStep(int stepIndex, int exposure_us, int period_us)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    stopProjection();
    QThread::msleep(30);

    if (!ensurePatternMode())
        return false;

    int flashIndex = stepIndex % qMax(1, m_flashImageCount);

    DLPC34XX_PatternOrderTableEntry_s entry;
    memset(&entry, 0, sizeof(entry));
    entry.PatSetIndex = static_cast<uint8_t>(flashIndex);
    entry.NumberOfPatternsToDisplay = 1;
    entry.RedIlluminator = DLPC34XX_IE_ENABLE;
    entry.GreenIlluminator = DLPC34XX_IE_ENABLE;
    entry.BlueIlluminator = DLPC34XX_IE_ENABLE;
    entry.IlluminationTime = exposure_us;
    entry.PreIlluminationDarkTime = 0;
    entry.PostIlluminationDarkTime = (period_us > exposure_us) ? (period_us - exposure_us) : 0;
    entry.PatternEntryIndex = 0;

    uint32_t ret = DLPC34XX_WritePatternOrderTableEntry(DLPC34XX_WC_START, &entry);
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("projectStep: 写入 POT 失败（step=%1, flash=%2）").arg(stepIndex).arg(flashIndex));
        return false;
    }

    return setupAndStartProjection(1, exposure_us, period_us, false);
}

bool ProjectorLink::projectWhite(int flashIndex, int exposure_us, int period_us)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    stopProjection();
    QThread::msleep(30);

    if (!ensurePatternMode())
        return false;

    if (flashIndex >= m_flashImageCount) {
        emit errorOccurred(QString("Flash图片索引 %1 超出范围 (共%2张)").arg(flashIndex).arg(m_flashImageCount));
        return false;
    }

    DLPC34XX_PatternOrderTableEntry_s entry;
    memset(&entry, 0, sizeof(entry));
    entry.PatSetIndex = static_cast<uint8_t>(flashIndex);
    entry.NumberOfPatternsToDisplay = 1;
    entry.RedIlluminator = DLPC34XX_IE_ENABLE;
    entry.GreenIlluminator = DLPC34XX_IE_ENABLE;
    entry.BlueIlluminator = DLPC34XX_IE_ENABLE;
    entry.IlluminationTime = exposure_us;
    entry.PreIlluminationDarkTime = 0;
    entry.PostIlluminationDarkTime = (period_us > exposure_us) ? (period_us - exposure_us) : 0;
    entry.PatternEntryIndex = 0;

    uint32_t ret = DLPC34XX_WritePatternOrderTableEntry(DLPC34XX_WC_START, &entry);
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred("projectWhite: 写入 POT 失败");
        return false;
    }

    if (!setupAndStartProjection(1, exposure_us, period_us, false))
        return false;

    emit logMessage(QString("全白参考图投影已启动：Flash索引=%1").arg(flashIndex));
    return true;
}

// ============================================================================
// Video 模式（Splash Screen 显示）
// ============================================================================

bool ProjectorLink::prepareVideoMode()
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    // 读取当前模式，仅当处于 Pattern 模式时才需要停止图案并切换
    DLPC34XX_OperatingMode_e mode;
    uint32_t ret = DLPC34XX_ReadOperatingModeSelect(&mode);
    if (ret != DLPC_SUCCESS) {
        // 重试一次，可能 Cypress 桥接需要额外时间
        QThread::msleep(100);
        ret = DLPC34XX_ReadOperatingModeSelect(&mode);
    }
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("prepareVideoMode: 读取模式失败（ret=%1）").arg(ret));
        return false;
    }

    QThread::msleep(30);  // 命令间隔

    if (mode == DLPC34XX_OM_SENS_INTERNAL_PATTERN || mode == DLPC34XX_OM_SENS_SPLASH_PATTERN) {
        ret = DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_STOP, 0);
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("停止 Pattern 投影失败（ret=%1）").arg(ret));
            return false;
        }
        QThread::msleep(150);  // DLPC3470 异步处理停止命令

        ret = DLPC34XX_WriteOperatingModeSelect(DLPC34XX_OM_SPLASH_SCREEN);
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("切换 Splash 模式失败（ret=%1）").arg(ret));
            return false;
        }
        QThread::msleep(200);  // 模式切换需要较长时间
    }

    QThread::msleep(30);  // 命令间隔

    // 读回 LED 状态
    uint16_t r = 0, g = 0, b = 0;
    bool rEn = false, gEn = false, bEn = false;
    DLPC34XX_ReadRgbLedCurrent(&r, &g, &b);
    QThread::msleep(30);
    DLPC34XX_ReadRgbLedEnable(&rEn, &gEn, &bEn);
    qDebug() << "[诊断] prepareVideoMode LED状态:"
             << "R=" << r << "G=" << g << "B=" << b
             << "rEn=" << rEn << "gEn=" << gEn << "bEn=" << bEn;

    m_projectorRunning = true;
    emit logMessage("已准备Video模式");
    return true;
}

bool ProjectorLink::switchToFlashImage(int index)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit errorOccurred("投影仪未连接");
        return false;
    }

    if (index < 0 || index >= m_flashImageCount) {
        emit errorOccurred(QString("图片索引 %1 超出范围（共%2张）").arg(index).arg(m_flashImageCount));
        return false;
    }

    uint32_t ret;

    // === I2C 命令执行辅助：出错后自动完全重置 Cypress 桥接 + 重试一次 ===
    auto execI2C = [&](const auto& op, const char* name) -> uint32_t {
        uint32_t r = op();
        if (r == DLPC_SUCCESS)
            return DLPC_SUCCESS;
        if (!g_i2cNeedsRecovery.exchange(false))
            return r;
        qDebug() << "[诊断] I2C 错误累积=" << g_i2cErrorCount.load()
                 << "，Cypress 桥接完全重置后重试" << name;
        g_i2cErrorCount = 0;
        if (resetCypressBridge()) {
            QThread::msleep(100);
            r = op();
            if (r == DLPC_SUCCESS) {
                qDebug() << "[诊断] 重置后" << name << "重试成功";
                return DLPC_SUCCESS;
            }
        } else {
            qDebug() << "[诊断] Cypress 桥接重置失败";
        }
        return r;
    };

    // === 首次调用或未就绪：完整初始化 ===
    if (!m_patternModeReady) {
        // I2C 总线恢复
        CYPRESS_I2C_RelinquishI2CBusAccess();
        QThread::msleep(100);
        CYPRESS_I2C_RequestI2CBusAccess();
        QThread::msleep(50);

        // 停止当前投影
        ret = execI2C([&]{ return DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_STOP, 0); },
                      "首次 STOP");
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("初始化投影模式失败：STOP ret=%1").arg(ret));
            return false;
        }
        QThread::msleep(100);

        // 读取当前模式（仅记录，不切换——TI 示例在 Splash 模式下写 POT）
        DLPC34XX_OperatingMode_e curMode = DLPC34XX_OM_SPLASH_SCREEN;
        execI2C([&]{ return DLPC34XX_ReadOperatingModeSelect(&curMode); }, "读取投影模式");
        qDebug() << "[诊断] 当前投影模式:" << curMode;

        // 设 LED
        const int defaultCurrent = qMax(1, m_ledCurrent);
        const int ledVal = qBound(1, defaultCurrent * 607 / 150, 4095);
        ret = execI2C([&]{ return DLPC34XX_WriteLedOutputControlMethod(DLPC34XX_LCM_MANUAL); },
                      "LED ControlMethod");
        if (ret != DLPC_SUCCESS) return false;
        QThread::msleep(30);
        ret = execI2C([&]{ return DLPC34XX_WriteRgbLedCurrent(
                static_cast<uint16_t>(ledVal),
                static_cast<uint16_t>(ledVal),
                static_cast<uint16_t>(ledVal)); },
                      "LED Current");
        if (ret != DLPC_SUCCESS) return false;
        QThread::msleep(30);
        ret = execI2C([&]{ return DLPC34XX_WriteRgbLedEnable(true, true, true); },
                      "LED Enable");
        if (ret != DLPC_SUCCESS) return false;
        QThread::msleep(30);

        // 写入单条目 POT（此时仍处于 Splash 模式，与 TI 示例顺序一致）
        // （POT 的 image/index 由下方快路径按 m_imageSwitchCount 填充）

        m_patternModeReady = true;
        m_imageSwitchCount = 0;
    }

    // === 每 3 张图做一次总线恢复（含 STOP），防止 I2C 累积超时 ===
    if (m_imageSwitchCount > 0 && m_imageSwitchCount % 3 == 0) {
        ret = execI2C([&]{ return DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_STOP, 0); },
                      "周期 STOP");
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("停止图案投影失败(index=%1, ret=%2)").arg(index).arg(ret));
            m_patternModeReady = false;
            return false;
        }
        QThread::msleep(50);
        CYPRESS_I2C_RelinquishI2CBusAccess();
        QThread::msleep(50);
        CYPRESS_I2C_RequestI2CBusAccess();
        QThread::msleep(30);
        g_i2cErrorCount = 0;
        g_i2cNeedsRecovery = false;
    }

    // === 快速切换：STOP → POT → START（3 条 I2C 命令） ===

    // 停止当前投影
    if (m_imageSwitchCount > 0 && m_imageSwitchCount % 3 != 0) {
        ret = execI2C([&]{ return DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_STOP, 0); },
                      "快速 STOP");
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("停止图案投影失败(index=%1, ret=%2)").arg(index).arg(ret));
            m_patternModeReady = false;
            return false;
        }
        QThread::msleep(30);
    }

    // Flash 中每张图片都是独立 Pattern Set；入口索引恒为 0。
    DLPC34XX_PatternOrderTableEntry_s entry;
    memset(&entry, 0, sizeof(entry));
    entry.PatSetIndex = static_cast<uint8_t>(index);
    entry.PatternEntryIndex = 0;
    entry.NumberOfPatternsToDisplay = 1;
    entry.RedIlluminator = DLPC34XX_IE_ENABLE;
    entry.GreenIlluminator = DLPC34XX_IE_ENABLE;
    entry.BlueIlluminator = DLPC34XX_IE_ENABLE;
    constexpr uint32_t illuminationTimeUs = 33000;
    uint32_t preDarkTimeUs = 0;
    uint32_t postDarkTimeUs = 0;
    entry.IlluminationTime = illuminationTimeUs;
    DLPC34XX_ValidateExposureTime_s exposureValidation{};
    ret = execI2C([&]{
        return DLPC34XX_ReadValidateExposureTime(
            DLPC34XX_PM_INTERNAL, DLPC34XX_ST_EIGHT_BIT_MONO,
            illuminationTimeUs, &exposureValidation);
    }, "验证单图曝光时间");
    qDebug() << "[诊断] 单图曝光验证: ret=" << ret
             << "supported=" << exposureValidation.ExposureTimeSupported
             << "minimum=" << exposureValidation.MinimumExposureTime
             << "pre=" << exposureValidation.PreExposureDarkTime
             << "post=" << exposureValidation.PostExposureDarkTime;
    if (ret != DLPC_SUCCESS
        || exposureValidation.ExposureTimeSupported != DLPC34XX_ETS_YES) {
        emit errorOccurred(QString("单图曝光时间%1us不受支持(ret=%2, min=%3)")
                           .arg(illuminationTimeUs).arg(ret)
                           .arg(exposureValidation.MinimumExposureTime));
        m_patternModeReady = false;
        return false;
    }
    preDarkTimeUs = exposureValidation.PreExposureDarkTime;
    postDarkTimeUs = exposureValidation.PostExposureDarkTime;
    entry.PreIlluminationDarkTime = preDarkTimeUs;
    entry.PostIlluminationDarkTime = postDarkTimeUs;
    // 首次调用先让控制器解析 Flash 中的 Pattern Set 索引表，再写当前单图 POT。
    if (m_imageSwitchCount == 0) {
        DLPC34XX_PatternOrderTableEntry_s reloadEntry{};
        ret = execI2C([&]{
            return DLPC34XX_WritePatternOrderTableEntry(DLPC34XX_WC_RELOAD_FROM_FLASH, &reloadEntry);
        }, "首次 RELOAD_FROM_FLASH");
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("从Flash加载索引表失败(ret=%1)").arg(ret));
            m_patternModeReady = false;
            return false;
        }
        QThread::msleep(50);
    }

    qDebug() << "[诊断] POT映射: image=" << index
             << "set=" << entry.PatSetIndex
             << "entry=" << entry.PatternEntryIndex;
    ret = execI2C([&]{ return DLPC34XX_WritePatternOrderTableEntry(DLPC34XX_WC_START, &entry); },
                  "WritePOT");
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("写入POT失败(image=%1, set=%2, entry=%3, ret=%4)")
                           .arg(index).arg(entry.PatSetIndex).arg(entry.PatternEntryIndex).arg(ret));
        m_patternModeReady = false;
        return false;
    }
    QThread::msleep(30);

    // 首次调用：回读 POT 验证，然后写 PatternConfiguration 再切模式
    if (m_imageSwitchCount == 0) {
        DLPC34XX_PatternOrderTableEntry_s readEntry;
        memset(&readEntry, 0, sizeof(readEntry));
        const uint32_t readRet = DLPC34XX_ReadPatternOrderTableEntry(0, &readEntry);
        qDebug() << "[诊断] POT回读: ret=" << readRet
                 << "PatSetIndex=" << readEntry.PatSetIndex
                 << "PatternEntryIndex=" << readEntry.PatternEntryIndex
                 << "NumPatterns=" << readEntry.NumberOfPatternsToDisplay
                 << "IllumTime=" << readEntry.IlluminationTime;
        if (readRet != DLPC_SUCCESS
            || readEntry.PatSetIndex != entry.PatSetIndex
            || readEntry.PatternEntryIndex != 0
            || readEntry.NumberOfPatternsToDisplay != 1) {
            emit errorOccurred(QString("POT回读不一致：请求set=%1 entry=0，实际set=%2 entry=%3 num=%4 ret=%5")
                               .arg(entry.PatSetIndex)
                               .arg(readEntry.PatSetIndex)
                               .arg(readEntry.PatternEntryIndex)
                               .arg(readEntry.NumberOfPatternsToDisplay)
                               .arg(readRet));
            m_patternModeReady = false;
            return false;
        }

        // 写 PatternConfiguration（旧版工作代码有此步骤）
        DLPC34XX_PatternConfiguration_s cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.SequenceType = DLPC34XX_ST_EIGHT_BIT_MONO;
        cfg.NumberOfPatterns = 1;
        cfg.RedIlluminator = DLPC34XX_IE_ENABLE;
        cfg.GreenIlluminator = DLPC34XX_IE_ENABLE;
        cfg.BlueIlluminator = DLPC34XX_IE_ENABLE;
        cfg.IlluminationTime = illuminationTimeUs;
        cfg.PreIlluminationDarkTime = preDarkTimeUs;
        cfg.PostIlluminationDarkTime = postDarkTimeUs;
        ret = execI2C([&]{ return DLPC34XX_WritePatternConfiguration(&cfg); },
                      "PatternConfig");
        if (ret != DLPC_SUCCESS) {
            emit errorOccurred(QString("写入PatternConfig失败(ret=%1)").arg(ret));
            m_patternModeReady = false;
            return false;
        }
        QThread::msleep(30);

        // 与 TI DLPC347x 官方样例一致：内部 Pattern 模式必须关闭 Trigger-In，
        // 否则 START 后状态停在 currentSet=0xFF、nextSet 已装载但等待外部触发。
        ret = execI2C([&]{
            return DLPC34XX_WriteTriggerOutConfiguration(
                DLPC34XX_TT_TRIGGER1, DLPC34XX_TE_ENABLE,
                DLPC34XX_TI_NOT_INVERTED, 0);
        }, "配置 TriggerOut1");
        if (ret != DLPC_SUCCESS) return false;
        QThread::msleep(30);

        ret = execI2C([&]{
            return DLPC34XX_WriteTriggerOutConfiguration(
                DLPC34XX_TT_TRIGGER2, DLPC34XX_TE_ENABLE,
                DLPC34XX_TI_NOT_INVERTED, 0);
        }, "配置 TriggerOut2");
        if (ret != DLPC_SUCCESS) return false;
        QThread::msleep(30);

        ret = execI2C([&]{
            return DLPC34XX_WriteTriggerInConfiguration(
                DLPC34XX_TE_DISABLE, DLPC34XX_TP_ACTIVE_HI);
        }, "禁用 TriggerIn");
        if (ret != DLPC_SUCCESS) return false;
        QThread::msleep(30);
        DLPC34XX_TriggerEnable_e triggerInEnable = DLPC34XX_TE_ENABLE;
        DLPC34XX_TriggerPolarity_e triggerInPolarity = DLPC34XX_TP_ACTIVE_HI;
        ret = execI2C([&]{
            return DLPC34XX_ReadTriggerInConfiguration(&triggerInEnable, &triggerInPolarity);
        }, "回读 TriggerIn");
        qDebug() << "[诊断] TriggerIn回读: ret=" << ret
                 << "enable=" << triggerInEnable
                 << "polarity=" << triggerInPolarity;
        if (ret != DLPC_SUCCESS || triggerInEnable != DLPC34XX_TE_DISABLE) {
            emit errorOccurred(QString("TriggerIn未能关闭(ret=%1, enable=%2)")
                               .arg(ret).arg(triggerInEnable));
            m_patternModeReady = false;
            return false;
        }
        QThread::msleep(30);

        ret = execI2C([&]{
            return DLPC34XX_WritePatternReadyConfiguration(
                DLPC34XX_TE_ENABLE, DLPC34XX_TP_ACTIVE_HI);
        }, "配置 PatternReady");
        if (ret != DLPC_SUCCESS) return false;
        QThread::msleep(30);
        // 切到 Internal Pattern 模式
        DLPC34XX_OperatingMode_e curMode;
        ret = execI2C([&]{ return DLPC34XX_ReadOperatingModeSelect(&curMode); },
                      "写POT后读模式");
        qDebug() << "[诊断] 写POT后模式:" << curMode;
        if (curMode != DLPC34XX_OM_SENS_INTERNAL_PATTERN) {
            ret = execI2C([&]{ return DLPC34XX_WriteOperatingModeSelect(DLPC34XX_OM_SENS_INTERNAL_PATTERN); },
                          "切Internal Pattern");
            if (ret != DLPC_SUCCESS) {
                emit errorOccurred(QString("切Internal Pattern失败(ret=%1)").arg(ret));
                m_patternModeReady = false;
                return false;
            }
            QThread::msleep(500);
            DLPC34XX_ReadOperatingModeSelect(&curMode);
            qDebug() << "[诊断] 模式切换验证: mode=" << curMode;
        }
    }

    // 启动（连续模式）
    ret = execI2C([&]{ return DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_START, 0xFF); },
                  "START");
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("启动失败(ret=%1)").arg(ret));
        m_patternModeReady = false;
        return false;
    }
    // PAUSE + RESET：锁定首帧持续显示，消除 RepeatCount 轮次间的暗场周期。
    // 与 TI DLPC347x 样例的 StepAllPatterns 中 START→PAUSE→RESET 顺序一致。
    QThread::msleep(30);
    ret = execI2C([&]{ return DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_PAUSE, 0xFF); },
                  "PAUSE");
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("PAUSE失败(ret=%1)").arg(ret));
        m_patternModeReady = false;
        return false;
    }
    QThread::msleep(30);
    ret = execI2C([&]{ return DLPC34XX_WriteInternalPatternControl(DLPC34XX_PC_RESET, 0xFF); },
                  "RESET");
    if (ret != DLPC_SUCCESS) {
        emit errorOccurred(QString("RESET失败(ret=%1)").arg(ret));
        m_patternModeReady = false;
        return false;
    }
    QThread::msleep(30);

    if (m_imageSwitchCount == 0) {
        // 最多等待 1 秒，直到 currentSet 切换到请求集合。
        DLPC34XX_InternalPatternStatus_s patternStatus{};
        bool patternStarted = false;
        for (int attempt = 0; attempt < 10; ++attempt) {
            QThread::msleep(100);
            const uint32_t statusRet = execI2C([&]{
                return DLPC34XX_ReadInternalPatternStatus(&patternStatus);
            }, "轮询PatternStatus");
            if (statusRet == DLPC_SUCCESS
                && patternStatus.CurrentPatSetIndex == entry.PatSetIndex) {
                patternStarted = true;
                break;
            }
        }

        uint16_t ledR = 0, ledG = 0, ledB = 0;
        const int rc = qMax(1, m_ledCurrent);
        const int rv = qBound(1, rc * 607 / 150, 4095);
        execI2C([&]{ return DLPC34XX_WriteLedOutputControlMethod(DLPC34XX_LCM_MANUAL); },
                "START后 LED ControlMethod");
        execI2C([&]{ return DLPC34XX_WriteRgbLedCurrent(
                static_cast<uint16_t>(rv),
                static_cast<uint16_t>(rv),
                static_cast<uint16_t>(rv)); }, "START后 LED Current");
        execI2C([&]{ return DLPC34XX_WriteRgbLedEnable(true, true, true); },
                "START后 LED Enable");
        QThread::msleep(50);

        execI2C([&]{ return DLPC34XX_ReadRgbLedCurrent(&ledR, &ledG, &ledB); }, "读LED电流");

        if (!patternStarted) {
            execI2C([&]{ return DLPC34XX_ReadInternalPatternStatus(&patternStatus); }, "最终PatternStatus");
        }

        DLPC34XX_SystemStatus_s systemStatus{};
        execI2C([&]{ return DLPC34XX_ReadSystemStatus(&systemStatus); }, "读SystemStatus");

        qDebug() << "[诊断] Pattern状态:"
                 << "ready=" << patternStatus.PatternReadyStatus
                 << "potEntries=" << patternStatus.NumPatOrderTableEntries
                 << "currentSet=" << patternStatus.CurrentPatSetIndex
                 << "displayed=" << patternStatus.NumPatDisplayedFromPatSet
                 << "nextSet=" << patternStatus.NextPatSetIndex;
        qDebug() << "[诊断] LED启动验证:"
                 << "R=" << ledR << "G=" << ledG << "B=" << ledB;
        qDebug() << "[诊断] SystemStatus:"
                 << "seqAbort=" << systemStatus.SequenceAbortError
                 << "seqErr=" << systemStatus.SequenceError
                 << "sensingErr=" << systemStatus.SensingError;
        const bool sensingOk = systemStatus.SequenceAbortError == DLPC34XX_E_NO_ERROR
                            && systemStatus.SequenceError == DLPC34XX_E_NO_ERROR
                            && systemStatus.SensingError == DLPC34XX_SE_NO_ERROR;
        if (!patternStarted || !sensingOk) {
            emit errorOccurred(QString("Pattern状态异常：请求set=%1，currentSet=%2 displayed=%3 ready=%4 seqAbort=%5 seqErr=%6 sensingErr=%7")
                               .arg(entry.PatSetIndex)
                               .arg(patternStatus.CurrentPatSetIndex)
                               .arg(patternStatus.NumPatDisplayedFromPatSet)
                               .arg(patternStatus.PatternReadyStatus)
                               .arg(systemStatus.SequenceAbortError)
                               .arg(systemStatus.SequenceError)
                               .arg(systemStatus.SensingError));
            m_patternModeReady = false;
            return false;
        }

        // 不再阻塞 LED 使能校验——Pattern 模式下使能位无效。
    }

    m_currentFlashImageIndex = index;
    m_projectorRunning = true;
    m_imageSwitchCount++;
    return true;
}

// ============================================================================
// 固件烧录（Pattern 数据烧写到 Flash）
// ============================================================================

bool ProjectorLink::buildFirmware(const QString &baseFirmwarePath,
                                   const QStringList &bmpFiles,
                                   const QString &outputFirmwarePath,
                                   int compression)
{
    Q_UNUSED(baseFirmwarePath);
    Q_UNUSED(compression);

    emit burnProgress(0, "正在读取BMP图案文件...");

    const int patternWidth = 1280;
    const int patternHeight = 720;
    const int patternCount = bmpFiles.size();
    const int patternSetCount = patternCount;

    if (patternCount <= 0) {
        emit burnLog("图案数量错误：没有可烧录的BMP图片");
        return false;
    }
    if (patternCount > 64) {
        emit burnLog(QString("图案数量错误：%1张超过DLPC3470 Pattern Order Table容量（最多64张）")
                     .arg(patternCount));
        return false;
    }

    std::vector<std::vector<uint8_t>> patternPixels(patternCount);
    std::vector<uint8_t> patternIsVertical(patternCount, false);

    for (int i = 0; i < patternCount; ++i) {
        const QString &bmpPath = bmpFiles[i];
        emit burnProgress(5 + (i * 55 / patternCount),
                          QString("正在处理图片 %1/%2...").arg(i + 1).arg(patternCount));
        emit burnLog(QString("处理: %1").arg(QFileInfo(bmpPath).fileName()));

        QImage image(bmpPath);
        if (image.isNull() || image.width() != patternWidth || image.height() != patternHeight) {
            emit burnLog(QString("图案无效：%1（需要1280x720 BMP）").arg(bmpPath));
            return false;
        }
        image = image.convertToFormat(QImage::Format_Grayscale8);

        // 逐张自动检测条纹方向：所有行一致 → 垂直条纹（纯色图如白图也满足）；
        // 否则每行内部一致 → 水平条纹
        bool isVertical = true;
        {
            const uchar *firstRow = image.constScanLine(0);
            for (int y = 1; y < patternHeight; ++y) {
                if (!std::equal(firstRow, firstRow + patternWidth, image.constScanLine(y))) {
                    isVertical = false;
                    break;
                }
            }
        }

        if (isVertical) {
            patternIsVertical[i] = true;
            std::vector<uint8_t> &line = patternPixels[i];
            line.resize(patternWidth);
            const uchar *middleRow = image.constScanLine(patternHeight / 2);
            std::copy(middleRow, middleRow + patternWidth, line.begin());
        } else {
            std::vector<uint8_t> &line = patternPixels[i];
            line.resize(patternHeight);
            for (int y = 0; y < patternHeight; ++y) {
                const uchar *row = image.constScanLine(y);
                line[y] = row[patternWidth / 2];
                for (int x = 0; x < patternWidth; ++x) {
                    if (row[x] != line[y]) {
                        emit burnLog(QString("图案%1不是有效条纹（各行既不一致，也不全是水平条纹）")
                                     .arg(QFileInfo(bmpPath).fileName()));
                        return false;
                    }
                }
            }
        }
    }

    // 每张图片单独作为一个 Pattern Set。该控制器固件忽略非零的
    // PatternEntryIndex，因此所有 Set 都只有一个图案且入口索引恒为 0。
    std::vector<DLPC34XX_INT_PAT_PatternData_s> patterns(patternCount);
    std::vector<DLPC34XX_INT_PAT_PatternSet_s> patternSets(patternSetCount);
    std::vector<DLPC34XX_INT_PAT_PatternOrderTableEntry_s> patternOrderTable(patternSetCount);
    for (int i = 0; i < patternCount; ++i) {
        patterns[i] = {static_cast<uint32_t>(patternPixels[i].size()), patternPixels[i].data()};
        const auto direction = patternIsVertical[i]
            ? DLPC34XX_INT_PAT_DIRECTION_VERTICAL
            : DLPC34XX_INT_PAT_DIRECTION_HORIZONTAL;
        patternSets[i] = {DLPC34XX_INT_PAT_BITDEPTH_EIGHT, direction, 1, &patterns[i]};
        patternOrderTable[i] = {
            static_cast<uint8_t>(i), 1, DLPC34XX_INT_PAT_ILLUMINATION_RGB, false,
            200000, 1000, 1000, 0
        };
    }

    const uint32_t expectedSize = DLPC34XX_INT_PAT_GetPatternDataBlockSize(
        DLPC34XX_INT_PAT_DMD_DLP3010, patternSetCount, patternSets.data(),
        patternSetCount, patternOrderTable.data());
    if (expectedSize == UINT32_MAX) {
        emit burnLog("生成图案数据失败：不支持DLP3010 DMD");
        return false;
    }

    emit burnProgress(65, "正在生成TI Pattern Data Block...");
    QByteArray patternData;
    patternData.reserve(static_cast<int>(expectedSize));
    g_patternDataOutput = &patternData;
    const uint32_t generateRet = DLPC34XX_INT_PAT_GeneratePatternDataBlock(
        DLPC34XX_INT_PAT_DMD_DLP3010, patternSetCount, patternSets.data(),
        patternSetCount, patternOrderTable.data(),
        AppendPatternData, false, false);
    g_patternDataOutput = nullptr;
    if (generateRet != DLPC_SUCCESS || patternData.size() != static_cast<int>(expectedSize)
        || patternData.left(4) != "PATN") {
        emit burnLog(QString("生成图案数据失败：ret=%1，期望=%2字节，实际=%3字节")
                     .arg(generateRet).arg(expectedSize).arg(patternData.size()));
        return false;
    }

    QFile outputFile(outputFirmwarePath);
    if (!outputFile.open(QIODevice::WriteOnly | QIODevice::Truncate)
        || outputFile.write(patternData) != patternData.size()) {
        emit burnLog(QString("无法写入图案数据文件：%1").arg(outputFirmwarePath));
        return false;
    }
    outputFile.close();

    emit burnLog(QString("TI Pattern Data Block已生成：%1个单图Pattern Set，%2张图，%3字节")
                 .arg(patternSetCount).arg(patternCount).arg(patternData.size()));
    emit burnProgress(100, "固件构建完成");
    return true;
}

bool ProjectorLink::uploadFirmware(const QString &firmwarePath)
{
    QMutexLocker locker(&m_usbMutex);
    if (!m_connected) {
        emit burnLog("投影仪未连接");
        emit burnFinished(false, "投影仪未连接");
        return false;
    }

    emit burnLog("=== 开始烧录图案数据 ===");
    emit burnProgress(0, "读取图案数据文件...");

    // 读取图案数据
    QFile fwFile(firmwarePath);
    if (!fwFile.open(QIODevice::ReadOnly)) {
        emit burnFinished(false, QString("无法打开图案数据文件: %1").arg(firmwarePath));
        return false;
    }
    QByteArray fwData = fwFile.readAll();
    fwFile.close();

    long long dataLen = fwData.size();
    if (dataLen <= 0) {
        emit burnFinished(false, "图案数据文件为空");
        return false;
    }

    const int patternCount = PatternCountFromDataBlock(fwData);
    if (patternCount <= 0) {
        emit burnFinished(false, "图案数据格式无效：缺少 TI PATN 数据头，请重新从 BMP 生成后烧录");
        return false;
    }
    if (patternCount > 64) {
        emit burnFinished(false, QString("图案数量错误：%1张超过LUT上限64张").arg(patternCount));
        return false;
    }

    // 注意：PATN 数据块直接写入 Sensing Pattern Data 区，TI 控制器按字节原样存储，
    // 不添加任何头部信息。DLPC3470 在启动时扫描分区偏移 0 处的 PATN 魔数，
    // 因此数据必须从偏移 0 开始。不要前插哑字节。
    dataLen = fwData.size();

    emit burnLog(QString("图案数据: %1 张, %2 KB")
                 .arg(patternCount).arg(dataLen / 1024.0, 0, 'f', 1));

    // 停止投影
    stopProjection();
    QThread::msleep(100);

    // === I2C 总线恢复 + 控制器就绪验证 ===
    // DLPC3470 在连接阶段读取 Splash Header 等连续 I2C 操作后，Cypress I2C 引擎可能状态腐化，
    // 简单的 relinquish/request 无法恢复（CY_ERROR_IO_TIMEOUT=11 持续出现）。
    // 策略：先尝试简单恢复，失败则完全重置 Cypress 桥接（关闭+重开USB句柄）。
    emit burnLog("I2C 总线恢复中...");
    CYPRESS_I2C_RelinquishI2CBusAccess();
    QThread::msleep(200);
    if (!CYPRESS_I2C_RequestI2CBusAccess()) {
        emit burnFinished(false, "Flash操作前I2C总线请求失败");
        return false;
    }
    QThread::msleep(100);

    // 验证控制器就绪：读取 ShortStatus 确认能正常通信
    bool controllerReady = false;
    for (int i = 0; i < 3; i++) {
        DLPC34XX_ShortStatus_s preCheck;
        uint32_t checkRet = DLPC34XX_ReadShortStatus(&preCheck);
        if (checkRet == DLPC_SUCCESS) {
            emit burnLog(QString("控制器就绪 (SystemInit=%1, App=%2)")
                         .arg(preCheck.SystemInitialized).arg(preCheck.Application));
            controllerReady = true;
            break;
        }
        emit burnLog(QString("控制器就绪检查第 %1 次失败 (ret=%2)").arg(i + 1).arg(checkRet));
    }

    // 简单恢复失败 → 执行 Cypress 桥接完全重置
    if (!controllerReady) {
        emit burnLog("简单I2C恢复失败，执行 Cypress 桥接完全重置...");
        if (!resetCypressBridge()) {
            emit burnFinished(false, "Cypress 桥接重置后控制器仍无应答，请检查DLP板供电和I2C连线");
            return false;
        }
    }

    // 选择 Flash 数据类型：Sensing Pattern Data（带重试 + 完全重置）
    // DLPC3470 首次接收 Flash 命令可能超时（已知硬件行为），重试后可成功
    emit burnProgress(5, "选择Flash数据类型...");
    uint32_t ret = FAIL;
    for (int attempt = 0; attempt < 3; attempt++) {
        ret = DLPC34XX_WriteFlashDataTypeSelect(DLPC34XX_FDTS_ENTIRE_SENS_PATTERN_DATA);
        if (ret == DLPC_SUCCESS) {
            // 额外验证：发送一个简单读取确认控制器仍在响应
            DLPC34XX_ShortStatus_s verifyStatus;
            if (DLPC34XX_ReadShortStatus(&verifyStatus) == DLPC_SUCCESS) {
                emit burnLog("Flash数据类型选择成功");
                break;
            }
        }
        emit burnLog(QString("WriteFlashDataTypeSelect 第 %1 次失败 (ret=%2), Cypress完全重置中...")
                     .arg(attempt + 1).arg(ret));
        if (!resetCypressBridge()) {
            emit burnFinished(false, "WriteFlashDataTypeSelect 失败且 Cypress 重置不成功");
            return false;
        }
    }
    if (ret != DLPC_SUCCESS) {
        emit burnFinished(false, QString("选择Flash数据类型失败 (重试3次+Cypress重置均失败, ret=%1)").arg(ret));
        return false;
    }

    // 预检查
    DLPC34XX_Error_e pkgStatus, pkgCollapsed, pkgId;
    ret = DLPC34XX_ReadFlashUpdatePrecheck(dataLen, &pkgStatus, &pkgCollapsed, &pkgId);
    if (ret != DLPC_SUCCESS || pkgStatus != DLPC34XX_E_NO_ERROR) {
        emit burnLog(QString("Flash预检查警告: ret=%1, pkgStatus=%2").arg(ret).arg(pkgStatus));
        // 继续执行，预检查不一定阻止烧录
    }

    // 擦除 Flash
    emit burnProgress(10, "擦除Flash...");
    ret = DLPC34XX_WriteFlashErase();
    if (ret != DLPC_SUCCESS) {
        emit burnFinished(false, QString("Flash擦除失败 (ret=%1)").arg(ret));
        return false;
    }

    // 等待擦除完成
    // DLPC34XX_FE_COMPLETE = 0x0，而擦除前 ShortStatus 默认也为 0，所以发送擦除
    // 命令后必须等待 >50ms 再开始轮询，避免将"未开始"误判为"已完成"。
    QThread::msleep(200);

    int eraseRetry = 0;
    while (eraseRetry < 200) {
        DLPC34XX_ShortStatus_s status = {};
        uint32_t ssRet = DLPC34XX_ReadShortStatus(&status);
        if (ssRet != DLPC_SUCCESS) {
            QThread::msleep(250);
            eraseRetry++;
            continue;
        }

        if (status.FlashEraseComplete == DLPC34XX_FE_COMPLETE) {
            if (status.FlashError != DLPC34XX_E_NO_ERROR) {
                emit burnFinished(false, QString("Flash擦除错误 (FlashError=%1)").arg(status.FlashError));
                return false;
            }
            emit burnLog("Flash擦除完成");
            break;
        }

        QThread::msleep(250);
        eraseRetry++;
        emit burnProgress(10 + eraseRetry / 4, QString("等待Flash擦除完成... (%1s)").arg(eraseRetry / 4));
    }
    if (eraseRetry >= 200) {
        emit burnFinished(false, "Flash擦除超时（50秒后擦除仍未完成）");
        return false;
    }

    // 擦除可能复位了 Flash 类型选择，重新选择 Sensing Pattern Data 区
    ret = DLPC34XX_WriteFlashDataTypeSelect(DLPC34XX_FDTS_ENTIRE_SENS_PATTERN_DATA);
    if (ret != DLPC_SUCCESS) {
        emit burnFinished(false, QString("擦除后重新选择Flash数据类型失败 (ret=%1)").arg(ret));
        return false;
    }
    QThread::msleep(30);

    // 设置写入数据块大小（控制器需要提前知道块大小）
    const uint16_t chunkSize = 256;
    ret = DLPC34XX_WriteFlashDataLength(chunkSize);
    if (ret != DLPC_SUCCESS) {
        emit burnFinished(false, QString("设置Flash数据块大小失败 (ret=%1)").arg(ret));
        return false;
    }

    // 写入数据（分块写入，每块 chunkSize 字节，最后一块用 0 填充。
    // 注意：FlashDataLength 在 WriteFlashStart 前设置后不可更改，
    // 更改会导致控制器复位写入位置。）
    long long offset = 0;
    bool firstChunk = true;
    uint8_t writeBuf[256];

    while (offset < dataLen) {
        long long remaining = dataLen - offset;
        uint16_t writeLen = static_cast<uint16_t>(qMin((long long)chunkSize, remaining));

        memset(writeBuf, 0, sizeof(writeBuf));
        memcpy(writeBuf, reinterpret_cast<const uint8_t*>(fwData.constData()) + offset, writeLen);

        if (firstChunk) {
            ret = DLPC34XX_WriteFlashStart(chunkSize, writeBuf);
            firstChunk = false;
        } else {
            ret = DLPC34XX_WriteFlashContinue(chunkSize, writeBuf);
        }

        if (ret != DLPC_SUCCESS) {
            emit burnFinished(false, QString("Flash写入失败 (offset=%1, ret=%2)").arg(offset).arg(ret));
            return false;
        }

        offset += writeLen;
        QThread::msleep(5);  // 给控制器处理时间（256字节块需稍长延迟）
        int pct = 20 + (int)(offset * 75 / dataLen);
        emit burnProgress(pct, QString("写入Flash... %1%").arg(pct - 20));
    }

    emit burnProgress(98, "写入完成");

    // 写入完成后读取 ShortStatus 检查 FlashError
    {
        QThread::msleep(50);
        DLPC34XX_ShortStatus_s status = {};
        uint32_t ssRet = DLPC34XX_ReadShortStatus(&status);
        if (ssRet == DLPC_SUCCESS) {
            emit burnLog(QString("写入完成状态: FlashError=%1 SensingSequenceError=%2")
                         .arg(status.FlashError).arg(status.SensingSequenceError));
            if (status.FlashError != DLPC34XX_E_NO_ERROR) {
                emit burnFinished(false, QString("Flash写入后检测到错误 (FlashError=%1)").arg(status.FlashError));
                return false;
            }
        } else {
            emit burnLog(QString("写入后读取ShortStatus失败 (ret=%1)").arg(ssRet));
        }
    }
    m_flashImageCount = patternCount;
    m_patternModeReady = false;
    m_imageSwitchCount = 0;
    emit burnLog(QString("已写入 %1 个图案 (%2 字节)").arg(m_flashImageCount).arg(dataLen));
    {
        QSettings settings("ScanStruct", "ProjectorLink");
        settings.setValue("flashImageCount", m_flashImageCount);
    }
    emit burnProgress(100, "烧录完成！");
    emit burnLog("=== 图案数据烧录成功，请断电重启DLP板后重新连接 ===");
    emit burnFinished(true, "烧录完成，请断电重启DLP板后重新连接");
    return true;
}

bool ProjectorLink::waitForBootloaderReady(int timeoutMs)
{
    // DLPC34XX 不需要 bootloader 模式，直接在正常模式下操作 Flash
    Q_UNUSED(timeoutMs);
    return true;
}

bool ProjectorLink::resetCypressBridge()
{
    // 完全重置 Cypress USB-Serial 桥接：
    // 关闭 USB 句柄 → 延时 → 重新打开 → 配置 I2C → 请求总线 → 验证通信
    // 当简单的 relinquish/request 无法恢复 I2C 超时（CY_ERROR_IO_TIMEOUT=11）时使用
    qDebug() << "[投影仪 I2C] 执行 Cypress 桥接完全重置...";
    emit burnLog("Cypress 桥接重置中（关闭+重开USB）...");

    // 保存当前从机地址（connectProjector 可能已切换到备用地址 0x1D）
    uint8_t savedSlaveAddr = CYPRESS_I2C_GetSlaveAddress();

    CYPRESS_I2C_RelinquishI2CBusAccess();
    CYPRESS_I2C_Disconnect();
    QThread::msleep(500);  // 等待 USB 设备完全释放

    // 重新连接
    if (!CYPRESS_I2C_ConnectToCyI2C()) {
        qDebug() << "[投影仪 I2C] Cypress 重连失败:" << CYPRESS_I2C_GetLastConnectError();
        emit burnLog(QString("Cypress 重连失败: %1").arg(CYPRESS_I2C_GetLastConnectError()));
        return false;
    }

    // 恢复从机地址（ConnectToCyI2C 会重置为默认 0x1B）
    CYPRESS_I2C_SetSlaveAddress(savedSlaveAddr);

    QThread::msleep(200);

    if (!CYPRESS_I2C_RequestI2CBusAccess()) {
        qDebug() << "[投影仪 I2C] Cypress 重连后总线请求失败";
        emit burnLog("Cypress 重连后 I2C 总线请求失败");
        return false;
    }

    QThread::msleep(100);

    // 验证 DLPC3470 能正常通信
    for (int i = 0; i < 3; i++) {
        DLPC34XX_ShortStatus_s status;
        uint32_t ret = DLPC34XX_ReadShortStatus(&status);
        if (ret == DLPC_SUCCESS) {
            qDebug() << "[投影仪 I2C] Cypress 重置后通信恢复, SystemInit=" << status.SystemInitialized
                     << "slaveAddr=0x" << Qt::hex << savedSlaveAddr;
            emit burnLog("Cypress 桥接重置成功，控制器通信恢复");
            return true;
        }
        qDebug() << "[投影仪 I2C] 重置后验证第" << (i+1) << "次失败, ret=" << ret;

        // 首次验证失败且地址不是默认的，尝试切换到备用地址
        if (i == 0 && savedSlaveAddr == (0x36 >> 1)) {
            uint8_t altAddr = 0x3A >> 1;
            qDebug() << "[投影仪 I2C] 尝试备用地址 0x" << Qt::hex << altAddr;
            CYPRESS_I2C_SetSlaveAddress(altAddr);
        }
        QThread::msleep(200);
    }

    emit burnLog("Cypress 桥接重置后控制器仍无应答");
    return false;
}
