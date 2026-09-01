#include "plane_geometry.h"
#include <opencv2/flann.hpp>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <QCoreApplication>
#include <unordered_map>

std::vector<cv::Point3f> PlaneGeometry::statisticalOutlierRemoval(
    const std::vector<cv::Point3f> &points, int k, double multiplier)
{
    int n = static_cast<int>(points.size());
    if (n <= k) return points;

    cv::Mat ptsMat(n, 3, CV_32F);
    for (int i = 0; i < n; ++i) {
        ptsMat.at<float>(i, 0) = points[i].x;
        ptsMat.at<float>(i, 1) = points[i].y;
        ptsMat.at<float>(i, 2) = points[i].z;
    }

    cv::flann::Index flannIndex(ptsMat, cv::flann::KDTreeIndexParams(1));

    std::vector<double> meanDists(n);
    std::vector<int> indices(k + 1);
    std::vector<float> dists(k + 1);

    for (int i = 0; i < n; ++i) {
        cv::Mat query = ptsMat.row(i);
        flannIndex.knnSearch(query, indices, dists, k + 1);
        double sum = 0;
        for (int j = 1; j <= k; ++j) {
            sum += std::sqrt(static_cast<double>(dists[j]));
        }
        meanDists[i] = sum / k;
        if ((i & 8191) == 0)
            QCoreApplication::processEvents();
    }

    double globalMean = 0, globalStd = 0;
    for (double d : meanDists) globalMean += d;
    globalMean /= n;
    for (double d : meanDists) {
        double diff = d - globalMean;
        globalStd += diff * diff;
    }
    globalStd = std::sqrt(globalStd / n);

    double threshold = globalMean + multiplier * globalStd;

    std::vector<cv::Point3f> filtered;
    filtered.reserve(n);
    for (int i = 0; i < n; ++i) {
        if (meanDists[i] <= threshold) {
            filtered.push_back(points[i]);
        }
    }
    return filtered;
}

std::vector<cv::Point3f> PlaneGeometry::voxelGridDownsample(
    const std::vector<cv::Point3f> &points, float voxelSize)
{
    if (points.empty() || voxelSize <= 0) return points;

    float invV = 1.0f / voxelSize;

    struct VoxelKey {
        int ix, iy, iz;
        bool operator==(const VoxelKey &o) const { return ix == o.ix && iy == o.iy && iz == o.iz; }
    };
    struct VoxelKeyHash {
        size_t operator()(const VoxelKey &k) const {
            return ((size_t)(unsigned)k.ix * 73856093)
                 ^ ((size_t)(unsigned)k.iy * 19349663)
                 ^ ((size_t)(unsigned)k.iz * 83492791);
        }
    };

    std::unordered_map<VoxelKey, std::vector<cv::Point3f>, VoxelKeyHash> grid;
    for (const auto &p : points) {
        VoxelKey k{ (int)std::floor(p.x * invV),
                    (int)std::floor(p.y * invV),
                    (int)std::floor(p.z * invV) };
        grid[k].push_back(p);
    }

    std::vector<cv::Point3f> result;
    result.reserve(grid.size());
    for (auto &kv : grid) {
        auto &pts = kv.second;
        if (pts.size() == 1) {
            result.push_back(pts[0]);
        } else {
            cv::Point3f sum(0, 0, 0);
            for (const auto &p : pts) sum += p;
            result.emplace_back(sum.x / pts.size(), sum.y / pts.size(), sum.z / pts.size());
        }
    }
    return result;
}

static bool makePlaneFrom3Points(const cv::Point3f &p0, const cv::Point3f &p1,
                                  const cv::Point3f &p2, cv::Vec4f &plane)
{
    cv::Vec3f v1(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
    cv::Vec3f v2(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);
    cv::Vec3f n(v1[1] * v2[2] - v1[2] * v2[1],
                v1[2] * v2[0] - v1[0] * v2[2],
                v1[0] * v2[1] - v1[1] * v2[0]);
    float norm = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (norm <= std::numeric_limits<float>::epsilon()) return false;
    n /= norm;
    float d = -(n[0] * p0.x + n[1] * p0.y + n[2] * p0.z);
    plane = cv::Vec4f(n[0], n[1], n[2], d);
    return true;
}

static double pointToPlaneDist(const cv::Point3f &p, const cv::Vec4f &pl)
{
    return std::abs(pl[0] * p.x + pl[1] * p.y + pl[2] * p.z + pl[3]);
}

static bool refinePlanePCA(const std::vector<cv::Point3f> &points,
                            const cv::Vec4f &seed, double threshold,
                            cv::Vec4f &refined)
{
    std::vector<cv::Point3f> inliers;
    inliers.reserve(points.size());
    for (const auto &p : points) {
        if (pointToPlaneDist(p, seed) <= threshold) {
            inliers.push_back(p);
        }
    }
    if (inliers.size() < 3) return false;

    cv::Mat data(static_cast<int>(inliers.size()), 3, CV_32F);
    for (int i = 0; i < static_cast<int>(inliers.size()); ++i) {
        data.at<float>(i, 0) = inliers[i].x;
        data.at<float>(i, 1) = inliers[i].y;
        data.at<float>(i, 2) = inliers[i].z;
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
    refined = cv::Vec4f(normal[0], normal[1], normal[2], d);
    return true;
}

PlaneFitResult PlaneGeometry::fitPlaneRansac(const std::vector<cv::Point3f> &points,
                                              double distanceThreshold,
                                              int maxIterations,
                                              int minInliers)
{
    PlaneFitResult result;
    int n = static_cast<int>(points.size());
    if (n < 3) return result;

    std::mt19937 rng(42);
    std::uniform_int_distribution<int> dist(0, n - 1);

    cv::Vec4f bestPlane;
    int bestInliers = 0;

    for (int iter = 0; iter < maxIterations; ++iter) {
        int i0 = dist(rng), i1 = dist(rng), i2 = dist(rng);
        if (i0 == i1 || i1 == i2 || i0 == i2) continue;

        cv::Vec4f candidate;
        if (!makePlaneFrom3Points(points[i0], points[i1], points[i2], candidate)) continue;

        int count = 0;
        for (int j = 0; j < n; ++j) {
            if (pointToPlaneDist(points[j], candidate) <= distanceThreshold) {
                ++count;
            }
        }
        if (count > bestInliers) {
            bestInliers = count;
            bestPlane = candidate;
        }
        if ((iter & 511) == 0) QCoreApplication::processEvents();
    }

    if (bestInliers < minInliers) return result;

    cv::Vec4f refined;
    if (!refinePlanePCA(points, bestPlane, distanceThreshold, refined)) return result;

    int finalCount = 0;
    double sumDist = 0;
    for (int j = 0; j < n; ++j) {
        double d = pointToPlaneDist(points[j], refined);
        if (d <= distanceThreshold) {
            ++finalCount;
            sumDist += d;
        }
    }

    result.ok = true;
    result.plane = refined;
    result.inlierCount = finalCount;
    result.meanDistance = (finalCount > 0) ? sumDist / finalCount : 0.0;
    return result;
}
