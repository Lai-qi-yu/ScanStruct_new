#include "boltDetection.h"

#include "plane_geometry.h"

#include <algorithm>
#include <cmath>
#include <limits>

BoltDetectionResult BoltDetection::detect(const std::vector<cv::Point3f> &points,
                                          const BoltDetectionParams &params)
{
    BoltDetectionResult result;
    result.inputPointCount = static_cast<int>(points.size());

    std::vector<cv::Point3f> valid = validFinitePoints(points);
    if (valid.size() >= 30) {
        valid = PlaneGeometry::statisticalOutlierRemoval(valid, 10, 2.0);
    }
    result.usedPointCount = static_cast<int>(valid.size());

    if (valid.size() < 20) {
        result.message = QString::fromUtf8("ROI 有效点不足，无法检测");
        return result;
    }

    cv::Point3f axisPoint;
    cv::Point3f axisDirection;
    if (!fitAxisPca(valid, axisPoint, axisDirection)) {
        result.message = QString::fromUtf8("轴线拟合失败");
        return result;
    }

    cv::Vec4f plane;
    auto ransac = PlaneGeometry::fitPlaneRansac(valid, 0.2, 500, 30);
    if (ransac.ok) {
        plane = ransac.plane;
    } else if (!fitPlaneLeastSquares(valid, plane)) {
        result.message = QString::fromUtf8("基准面拟合失败");
        return result;
    }

    result.axisPoint = axisPoint;
    result.axisDirection = axisDirection;
    result.basePlane = plane;
    result.verticalityDeg = angleToCameraZDeg(axisDirection);
    result.heightDiffMm = heightRangeAlongPlaneNormal(valid, plane);
    result.verticalityPass = result.verticalityDeg <= params.verticalityThresholdDeg;
    result.heightDiffPass = result.heightDiffMm <= params.heightDiffThresholdMm;
    result.ok = true;
    result.message = QString::fromUtf8("检测完成");
    return result;
}

BoltDetectionResult BoltDetection::detect(const BoltDetectionInput &input,
                                          const BoltDetectionParams &params)
{
    BoltDetectionResult result;
    result.inputPointCount = static_cast<int>(input.topPlanePoints.size()
        + input.basePlanePoints.size() + input.heightMeasurePoints.size());

    std::vector<cv::Point3f> topPoints = validFinitePoints(input.topPlanePoints);
    std::vector<cv::Point3f> basePoints = validFinitePoints(input.basePlanePoints);
    std::vector<cv::Point3f> heightPoints = validFinitePoints(input.heightMeasurePoints);

    if (topPoints.size() >= 30) topPoints = PlaneGeometry::statisticalOutlierRemoval(topPoints, 10, 2.0);
    if (basePoints.size() >= 30) basePoints = PlaneGeometry::statisticalOutlierRemoval(basePoints, 10, 2.0);
    if (heightPoints.size() >= 30) heightPoints = PlaneGeometry::statisticalOutlierRemoval(heightPoints, 10, 2.0);

    auto topRansac = PlaneGeometry::fitPlaneRansac(topPoints, 0.2, 500, 30);
    if (topRansac.ok) {
        std::vector<cv::Point3f> inliers;
        inliers.reserve(topPoints.size());
        for (const auto &p : topPoints) {
            double d = std::abs(topRansac.plane[0] * p.x + topRansac.plane[1] * p.y
                                + topRansac.plane[2] * p.z + topRansac.plane[3]);
            if (d <= 0.2) inliers.push_back(p);
        }
        if (inliers.size() >= 10) {
            inliers = PlaneGeometry::statisticalOutlierRemoval(inliers, 10, 2.0);
        }
        if (inliers.size() >= 3) {
            fitPlaneLeastSquares(inliers, result.topPlane);
        } else {
            result.topPlane = topRansac.plane;
        }
        topPoints = inliers;
    } else if (!fitPlaneLeastSquares(topPoints, result.topPlane)) {
        result.message = QString::fromUtf8("顶面平面拟合失败");
        return result;
    }

    auto baseRansac = PlaneGeometry::fitPlaneRansac(basePoints, 0.2, 500, 30);
    if (baseRansac.ok) {
        std::vector<cv::Point3f> inliers;
        inliers.reserve(basePoints.size());
        for (const auto &p : basePoints) {
            double d = std::abs(baseRansac.plane[0] * p.x + baseRansac.plane[1] * p.y
                                + baseRansac.plane[2] * p.z + baseRansac.plane[3]);
            if (d <= 0.2) inliers.push_back(p);
        }
        if (inliers.size() >= 10) {
            inliers = PlaneGeometry::statisticalOutlierRemoval(inliers, 10, 2.0);
        }
        if (inliers.size() >= 3) {
            fitPlaneLeastSquares(inliers, result.basePlane);
        } else {
            result.basePlane = baseRansac.plane;
        }
        basePoints = inliers;
    } else if (!fitPlaneLeastSquares(basePoints, result.basePlane)) {
        result.message = QString::fromUtf8("基准面平面拟合失败");
        return result;
    }

    result.topInlierPoints = topPoints;
    result.baseInlierPoints = basePoints;

    result.usedPointCount = static_cast<int>(topPoints.size() + basePoints.size() + heightPoints.size());

    result.verticalityDeg = planeAngleDeg(result.topPlane, result.basePlane);
    result.verticalityPass = result.verticalityDeg <= params.verticalityThresholdDeg;

    if (heightPoints.empty()) {
        result.ok = true;
        result.heightDiffPass = true;
        result.message = QString::fromUtf8("检测完成（仅垂直度）");
        return result;
    }

    std::vector<double> distances;
    result.heightDiffMm = medianAbsoluteDistanceToPlane(heightPoints, result.basePlane, &distances,
                                                        params.heightOutlierThresholdMm);
    if (distances.empty()) {
        result.ok = true;
        result.heightDiffPass = false;
        result.message = QString::fromUtf8("检测完成（高度差有效点全部超出量程，判不合格）");
        return result;
    }
    result.heightInRangePercent = percentInRange(distances, params.heightRangeMinMm, params.heightRangeMaxMm);
    result.heightDiffPass = result.heightDiffMm <= params.heightDiffThresholdMm;
    result.ok = true;
    result.message = QString::fromUtf8("检测完成");
    return result;
}

std::vector<cv::Point3f> BoltDetection::validFinitePoints(const std::vector<cv::Point3f> &points)
{
    std::vector<cv::Point3f> valid;
    valid.reserve(points.size());
    for (const cv::Point3f &p : points) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
            valid.push_back(p);
        }
    }
    return valid;
}

bool BoltDetection::fitAxisPca(const std::vector<cv::Point3f> &points,
                               cv::Point3f &centroid,
                               cv::Point3f &axis)
{
    if (points.size() < 3) return false;

    cv::Mat data(static_cast<int>(points.size()), 3, CV_32F);
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        data.at<float>(i, 0) = points[i].x;
        data.at<float>(i, 1) = points[i].y;
        data.at<float>(i, 2) = points[i].z;
    }

    cv::PCA pca(data, cv::Mat(), cv::PCA::DATA_AS_ROW);
    if (pca.eigenvectors.empty() || pca.mean.empty()) return false;

    centroid = cv::Point3f(pca.mean.at<float>(0, 0), pca.mean.at<float>(0, 1), pca.mean.at<float>(0, 2));
    axis = cv::Point3f(pca.eigenvectors.at<float>(0, 0),
                       pca.eigenvectors.at<float>(0, 1),
                       pca.eigenvectors.at<float>(0, 2));
    float norm = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
    if (norm <= std::numeric_limits<float>::epsilon()) return false;
    axis.x /= norm;
    axis.y /= norm;
    axis.z /= norm;
    if (axis.z < 0.0f) {
        axis.x = -axis.x;
        axis.y = -axis.y;
        axis.z = -axis.z;
    }
    return true;
}

bool BoltDetection::fitPlaneLeastSquares(const std::vector<cv::Point3f> &points,
                                         cv::Vec4f &plane)
{
    if (points.size() < 3) return false;

    cv::Mat data(static_cast<int>(points.size()), 3, CV_32F);
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        data.at<float>(i, 0) = points[i].x;
        data.at<float>(i, 1) = points[i].y;
        data.at<float>(i, 2) = points[i].z;
    }

    cv::PCA pca(data, cv::Mat(), cv::PCA::DATA_AS_ROW);
    if (pca.eigenvectors.rows < 3 || pca.mean.empty()) return false;

    cv::Vec3f normal(pca.eigenvectors.at<float>(2, 0),
                     pca.eigenvectors.at<float>(2, 1),
                     pca.eigenvectors.at<float>(2, 2));
    float norm = std::sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
    if (norm <= std::numeric_limits<float>::epsilon()) return false;
    normal /= norm;
    if (normal[2] < 0.0f) normal = -normal;

    cv::Point3f c(pca.mean.at<float>(0, 0), pca.mean.at<float>(0, 1), pca.mean.at<float>(0, 2));
    float d = -(normal[0] * c.x + normal[1] * c.y + normal[2] * c.z);
    plane = cv::Vec4f(normal[0], normal[1], normal[2], d);
    return true;
}

double BoltDetection::angleToCameraZDeg(const cv::Point3f &axis)
{
    double norm = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
    if (norm <= std::numeric_limits<double>::epsilon()) return 180.0;
    double cosValue = std::abs(axis.z) / norm;
    cosValue = std::clamp(cosValue, -1.0, 1.0);
    return std::acos(cosValue) * 180.0 / CV_PI;
}

double BoltDetection::planeAngleDeg(const cv::Vec4f &a, const cv::Vec4f &b)
{
    cv::Vec3d na(a[0], a[1], a[2]);
    cv::Vec3d nb(b[0], b[1], b[2]);
    double normA = cv::norm(na);
    double normB = cv::norm(nb);
    if (normA <= std::numeric_limits<double>::epsilon() || normB <= std::numeric_limits<double>::epsilon()) {
        return 180.0;
    }
    double cosValue = std::abs(na.dot(nb) / (normA * normB));
    cosValue = std::clamp(cosValue, -1.0, 1.0);
    return std::acos(cosValue) * 180.0 / CV_PI;
}

double BoltDetection::heightRangeAlongPlaneNormal(const std::vector<cv::Point3f> &points,
                                                   const cv::Vec4f &plane)
{
    const double norm = std::sqrt(plane[0] * plane[0] + plane[1] * plane[1] + plane[2] * plane[2]);
    if (norm <= std::numeric_limits<double>::epsilon()) return 0.0;

    double minDistance = std::numeric_limits<double>::max();
    double maxDistance = -std::numeric_limits<double>::max();
    for (const cv::Point3f &p : points) {
        double distance = (plane[0] * p.x + plane[1] * p.y + plane[2] * p.z + plane[3]) / norm;
        minDistance = std::min(minDistance, distance);
        maxDistance = std::max(maxDistance, distance);
    }
    if (minDistance == std::numeric_limits<double>::max()) return 0.0;
    return maxDistance - minDistance;
}

double BoltDetection::medianAbsoluteDistanceToPlane(const std::vector<cv::Point3f> &points,
                                                    const cv::Vec4f &plane,
                                                    std::vector<double> *distances,
                                                    double outlierThreshold)
{
    std::vector<double> localDistances;
    localDistances.reserve(points.size());
    const double norm = std::sqrt(plane[0] * plane[0] + plane[1] * plane[1] + plane[2] * plane[2]);
    if (norm <= std::numeric_limits<double>::epsilon()) return 0.0;

    for (const cv::Point3f &p : points) {
        double distance = (plane[0] * p.x + plane[1] * p.y + plane[2] * p.z + plane[3]) / norm;
        distance = std::abs(distance);
        if (distance <= outlierThreshold) {
            localDistances.push_back(distance);
        }
    }

    if (distances) *distances = localDistances;
    if (localDistances.empty()) return 0.0;

    std::sort(localDistances.begin(), localDistances.end());
    const size_t mid = localDistances.size() / 2;
    if (localDistances.size() % 2 == 1) return localDistances[mid];
    return (localDistances[mid - 1] + localDistances[mid]) * 0.5;
}

double BoltDetection::percentInRange(const std::vector<double> &values, double minValue, double maxValue)
{
    if (values.empty()) return 0.0;
    int count = 0;
    for (double value : values) {
        if (value >= minValue && value <= maxValue) ++count;
    }
    return static_cast<double>(count) / static_cast<double>(values.size()) * 100.0;
}
