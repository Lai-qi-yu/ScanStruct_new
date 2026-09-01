#ifndef DETECTIONPAGE_H
#define DETECTIONPAGE_H

#include <QWidget>
#include <QLabel>
#include <QRectF>
#include <opencv2/opencv.hpp>
#include <vector>

#include "boardConfig.h"
#include "boltDetection.h"
#include "detectionRoiConfig.h"
#include "detectionWorkflow.h"
#include "roiImageLabel.h"

class PointCloudViewer;

// 导轨多位置重建的单位置数据（拼接检测用）
struct PositionCloudData {
    QString label;          // 显示名，如 "位置1 (0.00mm)"
    double posMm = 0.0;     // 导轨位置（rail_pos.txt 记录值）
    cv::Point3f offset;     // 拼接到统一坐标系的平移量（世界系）
    QImage whiteImage;       // 该位置白图
    cv::Mat pointCloudMap;  // 该位置稠密点云图 (CV_32FC3)
};

namespace Ui {
class DetectionPage;
}

class DetectionPage : public QWidget
{
    Q_OBJECT

public:
    struct DetectionSettings {
        double verticalityThresholdDeg = 1.0;
        double heightDiffThresholdMm = 0.2;
        int ringInnerTop = 15;
        int ringOuterTop = 27;
        int ringBase = 40;
        int expandRadius = 40;
        int heightBaseRadius = 80;
    };

    explicit DetectionPage(QWidget *parent = nullptr);
    ~DetectionPage();

    void setContext(const QString &calibrationRoot,
                    const QString &reconstructionFolder,
                    const BoardConfig &boardConfig);
    void setDetectionSettings(const DetectionSettings &settings);
    void setPointCloudMap(const cv::Mat &pointCloudMap, const QImage &whiteImage);
    void setMultiPositionData(const QList<PositionCloudData> &positions);
    bool isMultiPositionMode() const { return m_multiPositionMode; }

signals:
    void backToMain();

private slots:
    void onClearRoiClicked();
    void onStartDetectionClicked();
    void onShowCloudClicked();
    void onCircleDrawn(CircleTarget target, const cv::Point2f &center, float radius);
    void onCirclesErased(const QRectF &imageRect);
    void onCircleMoved(CircleTarget target, int index, const cv::Point2f &newCenter);
    void onPositionChanged(int index);

private:
    QString calibrationXmlPath() const;
    QString whiteImagePath() const;
    bool loadWhiteImage();
    void log(const QString &text, bool error = false);
    void showResult(const std::vector<DetectionSubResult> &vertResults,
                    const std::vector<DetectionSubResult> &heightResults);
    void showPositionResult(const QString &positionLabel,
                            const std::vector<DetectionSubResult> &vertResults,
                            const std::vector<DetectionSubResult> &heightResults);
    void updateRoiInfoLabel();
    void clearResult();
    QImage loadWhiteImageFromCache() const;
    void cachePointCloud(const std::vector<cv::Point3f> &points,
                         const std::vector<cv::Vec3f> &colors);
    void updateResultLabel(QLabel *label, const QString &name, RoiResult result);
    void resetResultLabels();

    QString detectionRoiXmlPath() const;
    QString positionRoiXmlPath(int idx) const;
    void loadSavedDetectionRois();
    void loadPositionRoiConfigs();
    void saveDetectionRois();
    void updateRoiOverlays();
    void selectCircleTarget(CircleTarget target);
    void switchToPosition(int idx, bool forceReloadRois);
    void applyPositionResultsToLabel(int idx);
    void runMultiPositionDetection(const CalibrationData &calib, bool doVerticality, bool doHeightDiff);

    Ui::DetectionPage *ui;
    QString m_calibrationRoot;
    QString m_reconstructionFolder;
    BoardConfig m_boardConfig;
    DetectionSettings m_detectionSettings;
    CircleTarget m_activeCircleTarget = CircleTarget::None;
    DetectionRoiConfig m_roiConfig;
    std::vector<cv::Point3f> m_lastCloudPoints;
    std::vector<cv::Vec3f> m_lastCloudColors;
    bool m_hasLastCloud = false;
    cv::Mat m_cachedPointCloudMap;
    QImage m_cachedWhiteImage;
    bool m_hasCachedPointCloudMap = false;
    bool m_detecting = false;

    bool m_multiPositionMode = false;
    QList<PositionCloudData> m_positions;
    QVector<DetectionRoiConfig> m_positionRoiConfigs;
    int m_currentPositionIdx = -1;
    QVector<std::vector<DetectionSubResult>> m_positionVertResults;
    QVector<std::vector<DetectionSubResult>> m_positionHeightResults;
    bool m_hasMultiResults = false;
};

#endif
