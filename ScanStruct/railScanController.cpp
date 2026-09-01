#include "railScanController.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>

RailScanController::RailScanController(QObject *parent)
    : QObject(parent)
{
    m_settleTimer = new QTimer(this);
    m_settleTimer->setSingleShot(true);
    connect(m_settleTimer, &QTimer::timeout, this, [this]() {
        if (m_state == State::Settling)
            beginCapture();
    });
}

void RailScanController::bind(MotorLink *motor, SyncWorker *worker, CaptureController *capture)
{
    m_motor = motor;
    m_worker = worker;
    m_capture = capture;

    connect(m_motor, &MotorLink::motionFinished, this,
            [this](bool ok, double posMm, const QString &error) {
        if (m_state == State::Idle)
            return;
        if (m_state == State::Homing) {
            if (!ok) {
                failScan(QString("回零失败: %1").arg(error));
                return;
            }
            emit scanLog(QString("回零完成，当前位置 %1mm").arg(posMm, 0, 'f', 2));
            applySpeed();
        } else if (m_state == State::Moving) {
            if (!ok) {
                failScan(QString("移动到 %1mm 失败: %2")
                             .arg(m_positions.value(m_posIndex), 0, 'f', 2).arg(error));
                return;
            }
            m_state = State::Settling;
            emit scanProgress(m_posIndex + 1, m_positions.size(), m_positions[m_posIndex],
                              QString::fromUtf8("运动到位，稳定等待"));
            emit scanLog(QString("位置 %1mm 到位，等待 %2ms 稳定")
                             .arg(m_positions[m_posIndex], 0, 'f', 2).arg(m_cfg.settleMs));
            m_settleTimer->start(m_cfg.settleMs);
        }
    });

    connect(m_motor, &MotorLink::commandFinished, this,
            [this](const QString &cmd, bool ok, const QString &detail) {
        if (m_state == State::Idle)
            return;
        // MotorDialog 的周期 status 查询会频繁触发本信号，只认设速命令
        if (m_state == State::SettingSpeed
            && cmd.compare(m_speedCmdText, Qt::CaseInsensitive) == 0) {
            if (!ok) {
                failScan(QString("设置速度失败: %1").arg(detail));
                return;
            }
            moveToPosition(0);
        }
    });

    connect(m_motor, &MotorLink::connectionChanged, this, [this](bool connected) {
        if (!connected && m_state != State::Idle)
            failScan(QString::fromUtf8("电机串口连接断开"));
    });
}

bool RailScanController::start(const RailScanConfig &config)
{
    if (m_state != State::Idle) {
        emit scanLog(QString::fromUtf8("导轨扫描已在进行中"));
        return false;
    }
    if (!m_motor || !m_motor->isOpen()) {
        emit scanFinished(false, QString::fromUtf8("电机串口未连接"), 0);
        return false;
    }
    if (config.stepMm <= 0.0 || config.endPosMm < config.startPosMm) {
        emit scanFinished(false, QString::fromUtf8("扫描参数无效（步距需>0且终点≥起点）"), 0);
        return false;
    }

    m_positions.clear();
    for (double p = config.startPosMm; p <= config.endPosMm + 1e-6; p += config.stepMm)
        m_positions.append(p);
    if (m_positions.isEmpty()) {
        emit scanFinished(false, QString::fromUtf8("扫描位置列表为空"), 0);
        return false;
    }

    m_cfg = config;
    m_posIndex = 0;
    m_completed = 0;
    m_currentBatchDir.clear();

    emit scanStarted();
    emit scanLog(QString::fromUtf8("=== 导轨扫描开始：共 %1 个位置（%2mm ~ %3mm，步距 %4mm）===")
                     .arg(m_positions.size())
                     .arg(config.startPosMm, 0, 'f', 2)
                     .arg(m_positions.last(), 0, 'f', 2)
                     .arg(config.stepMm, 0, 'f', 2));

    if (config.homeFirst) {
        m_state = State::Homing;
        emit scanProgress(0, m_positions.size(), 0.0, QString::fromUtf8("回零中"));
        m_motor->goHome();
    } else {
        applySpeed();
    }
    return true;
}

void RailScanController::abort()
{
    if (m_state == State::Idle)
        return;

    emit scanLog(QString::fromUtf8("用户请求停止导轨扫描"));
    if (m_state == State::Capturing) {
        // 采集中的停止交给 onCaptureFinished 收尾（result.stoppedByUser）
        m_worker->stopCollection();
    } else {
        failScan(QString::fromUtf8("用户停止"));
    }
}

void RailScanController::onCaptureFinished(const CaptureResult &result)
{
    if (m_state != State::Capturing)
        return;

    if (result.stoppedByUser) {
        failScan(QString::fromUtf8("用户停止采集"));
        return;
    }
    if (!result.success) {
        failScan(QString::fromUtf8("采集失败: %1").arg(result.errorMessage));
        return;
    }

    // 记录本批次位置元数据，多位置重建按此拼接
    QFile f(m_currentBatchDir + "/rail_pos.txt");
    if (f.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        f.write(QString("pos_mm=%1\n")
                    .arg(m_positions[m_posIndex], 0, 'f', 3).toUtf8());
        f.close();
    } else {
        failScan(QString::fromUtf8("写入 rail_pos.txt 失败: %1").arg(m_currentBatchDir));
        return;
    }

    m_completed++;
    m_capture->incrementReconstructBatch();
    emit scanLog(QString::fromUtf8("位置 %1mm 采集完成 → %2")
                     .arg(m_positions[m_posIndex], 0, 'f', 2).arg(m_currentBatchDir));

    advanceToNextPosition();
}

void RailScanController::applySpeed()
{
    m_state = State::SettingSpeed;
    m_speedCmdText = QString("speed %1").arg(qBound(1, m_cfg.speedHz, 10000));
    emit scanProgress(m_posIndex, m_positions.size(),
                      m_positions.isEmpty() ? 0.0 : m_positions[m_posIndex],
                      QString::fromUtf8("设置速度"));
    m_motor->setSpeed(m_cfg.speedHz);
}

void RailScanController::moveToPosition(int index)
{
    m_posIndex = index;
    m_state = State::Moving;
    const double pos = m_positions[index];
    emit scanProgress(index + 1, m_positions.size(), pos, QString::fromUtf8("移动中"));
    emit scanLog(QString::fromUtf8("移动到位置 %1/%2: %3mm")
                     .arg(index + 1).arg(m_positions.size()).arg(pos, 0, 'f', 2));
    m_motor->moveAbsolute(pos);
}

void RailScanController::beginCapture()
{
    m_state = State::Capturing;
    m_currentBatchDir = nextBatchDir();
    emit scanProgress(m_posIndex + 1, m_positions.size(), m_positions[m_posIndex],
                      QString::fromUtf8("采集中"));
    emit scanLog(QString::fromUtf8("位置 %1mm 开始采集 → %2")
                     .arg(m_positions[m_posIndex], 0, 'f', 2).arg(m_currentBatchDir));

    CaptureSessionConfig cfg = m_cfg.captureBase;
    cfg.dataDir = m_currentBatchDir;
    cfg.purpose = CapturePurpose::Reconstruction;
    m_worker->startCollection(cfg);
}

void RailScanController::advanceToNextPosition()
{
    if (m_posIndex + 1 >= m_positions.size()) {
        finishScan(true, QString::fromUtf8("导轨扫描完成：%1 个位置全部采集成功")
                             .arg(m_completed));
        return;
    }
    moveToPosition(m_posIndex + 1);
}

void RailScanController::failScan(const QString &reason)
{
    if (m_state == State::Idle)
        return;
    if (m_state == State::Moving || m_state == State::Homing) {
        m_motor->cancelMotionMonitor();
        m_motor->stopMotor();
    }
    m_settleTimer->stop();
    finishScan(false, QString::fromUtf8("导轨扫描中止：%1（已完成 %2 个位置）")
                             .arg(reason).arg(m_completed));
}

void RailScanController::finishScan(bool ok, const QString &summary)
{
    m_state = State::Idle;
    emit scanLog(QString::fromUtf8("=== %1 ===").arg(summary));
    emit scanFinished(ok, summary, m_completed);
}

QString RailScanController::nextBatchDir()
{
    // 跳过磁盘上已有图片的批次目录，避免覆盖旧数据
    while (true) {
        const QString dir = m_capture->nextReconstructDir(m_cfg.rootFolder);
        const QStringList bmps = QDir(dir).entryList(
            QStringList() << "*.bmp" << "*.BMP", QDir::Files);
        if (bmps.isEmpty())
            return dir;
        m_capture->incrementReconstructBatch();
    }
}
