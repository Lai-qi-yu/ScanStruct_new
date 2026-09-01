#include "captureController.h"

CaptureController::CaptureController(QObject *parent)
    : QObject(parent)
{
}

QString CaptureController::nextCalibDir(const QString &rootFolder)
{
    QString batchDir = QString("%1/calib/%2").arg(rootFolder)
        .arg(m_batchIndex, 2, 10, QChar('0'));
    QDir().mkpath(batchDir);
    m_currentDataDir = batchDir;
    return batchDir;
}

QString CaptureController::nextReconstructDir(const QString &rootFolder)
{
    QString batchDir = QString("%1/reconstruct/%2").arg(rootFolder)
        .arg(m_reconstructBatchIndex, 2, 10, QChar('0'));
    QDir().mkpath(batchDir);
    m_currentDataDir = batchDir;
    return batchDir;
}

void CaptureController::setCollecting(bool collecting)
{
    if (m_collecting != collecting) {
        m_collecting = collecting;
        emit collectingStateChanged(collecting);
    }
}
