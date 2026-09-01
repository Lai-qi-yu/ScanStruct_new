#ifndef BOLTDETECTION_H
#define BOLTDETECTION_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <QString>

struct BoltDetectionParams {
    double verticalityThresholdDeg = 0.5;
    double heightDiffThresholdMm = 0.2;
    double heightRangeMinMm = 0.1;
    double heightRangeMaxMm = 0.5;
    double heightOutlierThresholdMm = 2.0;  // 高度测量点离群值过滤阈值(剔除距基准面过远的点后再取中位数)
};

struct BoltDetectionInput {
    std::vector<cv::Point3f> topPlanePoints;
    std::vector<cv::Point3f> basePlanePoints;
    std::vector<cv::Point3f> heightMeasurePoints;
};

struct BoltDetectionResult {
    bool ok = false;
    bool verticalityPass = false;
    bool heightDiffPass = false;
    double verticalityDeg = 0.0;
    double heightDiffMm = 0.0;
    double heightInRangePercent = 0.0;
    int inputPointCount = 0;
    int usedPointCount = 0;
    QString message;
    cv::Point3f axisPoint;
    cv::Point3f axisDirection;
    cv::Vec4f topPlane;
    cv::Vec4f basePlane;
    std::vector<cv::Point3f> topInlierPoints;
    std::vector<cv::Point3f> baseInlierPoints;
};

class BoltDetection
{
public:
    static BoltDetectionResult detect(const std::vector<cv::Point3f> &points,
                                      const BoltDetectionParams &params);
    static BoltDetectionResult detect(const BoltDetectionInput &input,
                                      const BoltDetectionParams &params);

    static double medianAbsoluteDistanceToPlane(const std::vector<cv::Point3f> &points,
                                                const cv::Vec4f &plane,
                                                std::vector<double> *distances = nullptr,
                                                double outlierThreshold = 2.0);

private:
    static std::vector<cv::Point3f> validFinitePoints(const std::vector<cv::Point3f> &points);
    static bool fitAxisPca(const std::vector<cv::Point3f> &points,
                           cv::Point3f &centroid,
                           cv::Point3f &axis);
    static bool fitPlaneLeastSquares(const std::vector<cv::Point3f> &points,
                                     cv::Vec4f &plane);
    static double angleToCameraZDeg(const cv::Point3f &axis);
    static double planeAngleDeg(const cv::Vec4f &a, const cv::Vec4f &b);
    static double heightRangeAlongPlaneNormal(const std::vector<cv::Point3f> &points,
                                               const cv::Vec4f &plane);
    static double percentInRange(const std::vector<double> &values, double minValue, double maxValue);
};

#endif
