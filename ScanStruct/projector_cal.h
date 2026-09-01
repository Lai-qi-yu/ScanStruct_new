#ifndef PROJECTOR_CAL_H
#define PROJECTOR_CAL_H

#include <QObject>
#include <QString>
#include <QStringList>
#include <QWidget>
#include <QProgressDialog>
#include <opencv2/opencv.hpp>
#include <vector>
#include "boardConfig.h"

struct CameraParams {
    cv::Mat intrinsicMatrix;
    cv::Mat distortionCoeffs;
    std::vector<cv::Mat> rotationVectors;
    std::vector<cv::Mat> translationVectors;
};

class PhaseUnwrap {
public:
    static cv::Mat rasterDiagramPhase(const std::vector<cv::Mat>& images,
                                       const std::vector<int>& frequencies);
    static void heterodynePhase(const std::vector<cv::Mat>& phaseImages,
                                const std::vector<int>& frequencies,
                                cv::Mat& unwrappedPhase);
    static void unwrapPhase(cv::Mat& phase);
    static cv::Mat computeModulation(const std::vector<cv::Mat>& images, const std::vector<int>& frequencies);

    struct PhaseAndMod {
        cv::Mat phase;
        cv::Mat modulation;
    };
    static PhaseAndMod rasterDiagramPhaseWithMod(const std::vector<cv::Mat>& images);
};

class projector_cal : public QObject
{
    Q_OBJECT

public:
    explicit projector_cal(QObject *parent = nullptr);

    // 传入标定文件夹路径，标定板配置，以及相机标定得到的角点数据
    int start(const QString &calibFolder,
              const BoardConfig &config,
              const std::vector<std::vector<cv::Point2f>> &cameraImagePoints,
              const QStringList &successSubDirs = QStringList(),
              QWidget *parentWidget = nullptr,
              QProgressDialog *externalProgress = nullptr);

 signals:
    void logMessage(const QString &msg);
    void calibComplete(double overallRms, const QList<double> &perImageErrors, const QStringList &imageNames);

private:
};

#endif // PROJECTOR_CAL_H
