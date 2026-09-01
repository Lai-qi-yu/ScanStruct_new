#include "syncWorker.h"
#include <QDir>
#include <QFileInfo>
#include <QElapsedTimer>
#include <QDebug>
#include <algorithm>
#include <vector>
#include <windows.h>
#pragma comment(lib, "winmm.lib")

SyncWorker::SyncWorker(QObject *parent)
    : QThread(parent)
    , m_running(false)
    , m_userRequestedStop(false)
    , m_projector(nullptr)
    , m_camera(nullptr)
    , m_saveWorker(new ImageSaveWorker(this))
{
}

SyncWorker::~SyncWorker()
{
    stopCollection();
    wait();
}

void SyncWorker::bindDevices(ProjectorLink *projector, camera_link *camera)
{
    m_projector = projector;
    m_camera = camera;
}

void SyncWorker::startCollection(const CaptureSessionConfig &config)
{
    if (m_running) {
        emit log("采集正在进行中");
        return;
    }

    m_saveWorker->resetCounts();
    m_config = config;
    m_running = true;
    m_userRequestedStop = false;

    start();    // 启动线程，调用 run()
}

void SyncWorker::stopCollection()
{
    m_userRequestedStop = true;
    m_running = false;
}

void SyncWorker::run()
{
    timeBeginPeriod(1);

    QDir().mkpath(m_config.dataDir);

    CaptureResult result;
    result.dataDir = m_config.dataDir;

    if (!m_projector) {
        result.errorMessage = "投影仪未绑定";
        emit log("错误：投影仪未绑定");
        emit collectionFinished(result);
        m_running = false;
        timeEndPeriod(1);
        return;
    }

    qDebug() << "[诊断] 采集启动：保持投影仪当前LED亮度，不在采集流程中写入LED电流";

    if (m_camera && m_camera->isGrabbing()) {
        if (m_config.captureMode == CaptureMode::SingleFrame) {
            m_camera->stopGrabbing();
            msleep(50);
        }
    }

    if (m_camera) {
        m_camera->setExposureTime(m_config.exposureUs);
        if (m_config.captureMode == CaptureMode::StreamFrame && !m_camera->isGrabbing()) {
            m_camera->startGrabbing();
        }
    }

    QElapsedTimer sessionTimer;
    sessionTimer.start();
    std::vector<qint64> switchMs, captureMs;
    qint64 totalWaitMs = 0;
    int streamFallbackCount = 0;

    for (int i = 0; i < m_config.flashCount && m_running; ++i) {
        if (!m_projector->isConnected()) {
            result.errorMessage = "投影仪断开连接";
            emit log("投影仪断开连接");
            break;
        }

        QElapsedTimer imgTimer;
        imgTimer.start();

        QElapsedTimer t;
        t.start();
        if (!m_projector->switchToFlashImage(i)) {
            result.errorMessage = QString("切换第%1张图案失败").arg(i + 1);
            emit log(QString("切换第%1张图案失败").arg(i + 1));
            break;
        }
        qint64 switchTime = t.elapsed();
        switchMs.push_back(switchTime);

        t.restart();
        msleep(m_config.stableDelayMs);
        totalWaitMs += t.elapsed();

        QImage image;
        if (m_camera) {
            t.restart();
            bool captureOk = false;
            bool usedFallback = false;
            quint64 beforeFrameId = 0;
            if (m_config.captureMode == CaptureMode::StreamFrame) {
                beforeFrameId = m_camera->currentFrameId();
                int frameTimeout = qMax(1000, m_config.exposureUs / 1000 + 500);
                captureOk = m_camera->captureFrameFromStreamAfter(beforeFrameId, image, frameTimeout);
                if (!captureOk) {
                    qDebug() << QString("[连续流回退] 第%1张: 等待新帧超时/失败, 回退到单帧抓取").arg(i + 1);
                    captureOk = m_camera->captureSingleFrame(image);
                    usedFallback = true;
                    if (captureOk) streamFallbackCount++;
                }
            } else {
                captureOk = m_camera->captureSingleFrame(image);
            }
            if (!captureOk || image.isNull()) {
                result.errorMessage = QString("采集失败: 第%1张").arg(i + 1);
                emit log(QString("采集失败: 第%1张").arg(i + 1));
                break;
            }
            qint64 captureTime = t.elapsed();
            captureMs.push_back(captureTime);

            emit frameCaptured(image);

            if (m_config.grayscale && image.format() != QImage::Format_Grayscale8) {
                image = image.convertToFormat(QImage::Format_Grayscale8);
            }

            QString fileName = QString("%1/%2.bmp")
                .arg(m_config.dataDir)
                .arg(i, 2, 10, QChar('0'));

            SaveTask task;
            task.image = image.copy();
            task.filePath = fileName;
            task.index = i + 1;
            m_saveWorker->enqueue(task);

            result.capturedCount++;
            emit captured(i + 1, fileName);
            emit progressed(i + 1, m_config.flashCount);

            if (m_config.captureMode == CaptureMode::StreamFrame) {
                quint64 afterFrameId = m_camera->currentFrameId();
                qDebug() << QString("[采集耗时] 第%1张: 切换=%2ms, 等待=%3ms, 抓拍=%4ms, 帧号=%5→%6%7")
                    .arg(i + 1)
                    .arg(switchTime)
                    .arg(m_config.stableDelayMs)
                    .arg(captureTime)
                    .arg(beforeFrameId)
                    .arg(afterFrameId)
                    .arg(usedFallback ? " [回退单帧]" : "");
            } else {
                qDebug() << QString("[采集耗时] 第%1张: 切换=%2ms, 等待=%3ms, 抓拍=%4ms, 单张合计=%5ms")
                    .arg(i + 1)
                    .arg(switchTime)
                    .arg(m_config.stableDelayMs)
                    .arg(captureTime)
                    .arg(imgTimer.elapsed());
            }
        }
    }

    if (m_camera) {
        if (m_config.captureMode == CaptureMode::SingleFrame && !m_camera->isGrabbing()) {
            m_camera->startGrabbing();
        }
    }

    // 成功采完25张时最后一张已经是白图，不再重复 STOP/切换。
    // 发生I2C错误时也不要继续发送清理命令，避免对卡死控制器连续轰击。
    if (m_projector && m_projector->isConnected() && result.errorMessage.isEmpty()
        && m_projector->getCurrentImageIndex() != 24) {
        m_projector->switchToFlashImage(24);
    }

    m_saveWorker->waitForEmpty();

    m_running = false;

    result.stoppedByUser = m_userRequestedStop && result.capturedCount < m_config.flashCount;
    result.success = (result.capturedCount == m_config.flashCount && m_saveWorker->failedCount() == 0);
    if (m_saveWorker->failedCount() > 0 && result.errorMessage.isEmpty()) {
        result.errorMessage = QString("%1 张图片保存失败").arg(m_saveWorker->failedCount());
    }

    qint64 sessionTotal = sessionTimer.elapsed();
    int count = static_cast<int>(captureMs.size());
    if (count > 0) {
        qint64 maxCapture = *std::max_element(captureMs.begin(), captureMs.end());
        qint64 minCapture = *std::min_element(captureMs.begin(), captureMs.end());
        qint64 avgCapture = 0;
        for (auto v : captureMs) avgCapture += v;
        avgCapture /= count;

        qDebug() << QString("[采集汇总] 总耗时=%1ms, 成功%2张, 平均单张=%3ms (保存已异步)")
            .arg(sessionTotal).arg(count).arg(sessionTotal / count);
        qDebug() << QString("[采集汇总] 切换: 平均=%1ms").arg(sessionTotal / count - avgCapture - m_config.stableDelayMs);
        qDebug() << QString("[采集汇总] 抓拍: 平均=%2ms, 最小=%3ms, 最大=%4ms")
            .arg(avgCapture).arg(minCapture).arg(maxCapture);
        qDebug() << QString("[采集汇总] 稳定等待: 总计=%1ms (每张%2ms x %3张)")
            .arg(totalWaitMs).arg(m_config.stableDelayMs).arg(count);
        qDebug() << QString("[采集汇总] 异步保存: 成功=%1, 失败=%2")
            .arg(m_saveWorker->successCount()).arg(m_saveWorker->failedCount());
        if (streamFallbackCount > 0) {
            qDebug() << QString("[采集汇总] 连续流回退单帧: %1 次").arg(streamFallbackCount);
        }
    } else {
        qDebug() << "[采集汇总] 未成功采集任何图片";
    }

    timeEndPeriod(1);
    emit collectionFinished(result);
}
