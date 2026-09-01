#ifndef PLANE_GEOMETRY_H
#define PLANE_GEOMETRY_H

#include <opencv2/opencv.hpp>
#include <vector>

struct PlaneFitResult {
    bool ok = false;
    cv::Vec4f plane;
    int inlierCount = 0;
    double meanDistance = 0.0;
};

class PlaneGeometry {
public:
    static std::vector<cv::Point3f> statisticalOutlierRemoval(
        const std::vector<cv::Point3f> &points, int k = 10, double multiplier = 2.0);

    static std::vector<cv::Point3f> voxelGridDownsample(
        const std::vector<cv::Point3f> &points, float voxelSize);

    static PlaneFitResult fitPlaneRansac(
        const std::vector<cv::Point3f> &points,
        double distanceThreshold = 0.2,
        int maxIterations = 500,
        int minInliers = 30);
};

#endif
