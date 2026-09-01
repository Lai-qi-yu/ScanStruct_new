#ifndef SYNCWORKER_H
#define SYNCWORKER_H

#include <QThread>
#include <QImage>
#include <QString>
#include <atomic>
#include "projLink.h"
#include "cameraLink.h"
#include "imageSaveWorker.h"

enum class CapturePurpose { Calibration, Reconstruction };
enum class CaptureMode { SingleFrame, StreamFrame };

struct CaptureSessionConfig {
    int flashCount = 0;
    QString dataDir;
    int exposureUs = 24000;
    int stableDelayMs = 200;
    int ledCurrentRed = 150;
    int ledCurrentGreen = 150;
    int ledCurrentBlue = 150;
    CapturePurpose purpose = CapturePurpose::Calibration;
    CaptureMode captureMode = CaptureMode::SingleFrame;
    bool grayscale = false;
};

struct CaptureResult {
    bool success = false;
    bool stoppedByUser = false;
    int capturedCount = 0;
    QString errorMessage;
    QString dataDir;
};

class SyncWorker : public QThread
{
    Q_OBJECT

public:
    explicit SyncWorker(QObject *parent = nullptr);
    ~SyncWorker();

    void startCollection(const CaptureSessionConfig &config);
    void stopCollection();
    void bindDevices(ProjectorLink *projector, camera_link *camera);

signals:
    void progressed(int currentIndex, int total);
    void captured(int index, const QString &filePath);
    void frameCaptured(const QImage &image);
    void log(const QString &message);
    void collectionFinished(const CaptureResult &result);

protected:
    void run() override;

private:
    std::atomic<bool> m_running;
    std::atomic<bool> m_userRequestedStop;
    CaptureSessionConfig m_config;

    ProjectorLink *m_projector;
    camera_link *m_camera;
    ImageSaveWorker *m_saveWorker;
};

#endif
