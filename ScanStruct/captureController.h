#ifndef CAPTURECONTROLLER_H
#define CAPTURECONTROLLER_H

#include <QString>
#include <QDir>
#include <functional>

#include "syncWorker.h"

class CaptureController : public QObject
{
    Q_OBJECT

public:
    explicit CaptureController(QObject *parent = nullptr);

    QString nextCalibDir(const QString &rootFolder);
    QString nextReconstructDir(const QString &rootFolder);
    QString currentDataDir() const { return m_currentDataDir; }

    int calibBatchIndex() const { return m_batchIndex; }
    int reconstructBatchIndex() const { return m_reconstructBatchIndex; }

    void resetCalibBatch() { m_batchIndex = 1; }
    void resetReconstructBatch() { m_reconstructBatchIndex = 1; }

    void incrementCalibBatch() { m_batchIndex++; }
    void incrementReconstructBatch() { m_reconstructBatchIndex++; }

    bool isCollecting() const { return m_collecting; }
    void setCollecting(bool collecting);

    void setCurrentFolder(const QString &folder) { m_selectedFolder = folder; }
    QString currentFolder() const { return m_selectedFolder; }

signals:
    void collectingStateChanged(bool collecting);
    void logMessage(const QString &text);

private:
    QString m_selectedFolder;
    QString m_currentDataDir;
    int m_batchIndex = 1;
    int m_reconstructBatchIndex = 1;
    bool m_collecting = false;
};

#endif
