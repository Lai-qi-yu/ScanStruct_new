#include "phase_unwrap.h"
#include <cmath>
#include <vector>
#include <algorithm>
#include <random>
#include <limits>

namespace {

// 用3点拟合平面 z = a*x + b*y + c，返回 true 表示成功
bool fitPlaneFrom3Points(const double p1[3], const double p2[3], const double p3[3],
                         double &a, double &b, double &c)
{
    double v1[3] = {p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]};
    double v2[3] = {p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]};

    // 法向量 n = v1 x v2
    double nx = v1[1] * v2[2] - v1[2] * v2[1];
    double ny = v1[2] * v2[0] - v1[0] * v2[2];
    double nz = v1[0] * v2[1] - v1[1] * v2[0];

    double normLen = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (normLen < 1e-12) return false;

    nx /= normLen; ny /= normLen; nz /= normLen;

    // 平面方程: nx*(x-x0) + ny*(y-y0) + nz*(z-z0) = 0
    // => z = -(nx/nz)*x - (ny/nz)*y + (nx*p1[0]+ny*p1[1]+nz*p1[2])/nz
    if (std::abs(nz) < 1e-6) return false; // 平面近似垂直，无法用 z=ax+by+c 表达

    a = -nx / nz;
    b = -ny / nz;
    c = (nx * p1[0] + ny * p1[1] + nz * p1[2]) / nz;
    return true;
}

// 点到平面 z = ax + by + c 的正交距离
inline double pointToPlaneDistance(double x, double y, double z, double a, double b, double c)
{
    double denom = std::sqrt(a * a + b * b + 1.0);
    if (denom < 1e-12) return std::numeric_limits<double>::max();
    return std::abs(a * x + b * y + c - z) / denom;
}

// 对给定点集做 LSQ 平面拟合 z = a*x + b*y + c
// 返回 true 表示成功，结果写入 a,b,c
bool lsqPlaneFit(const std::vector<double> &X, const std::vector<double> &Y,
                 const std::vector<double> &Z, double &a, double &b, double &c)
{
    int N = static_cast<int>(Z.size());
    if (N < 3) return false;

    double sum_x = 0, sum_y = 0, sum_z = 0;
    double sum_xx = 0, sum_yy = 0, sum_xy = 0;
    double sum_xz = 0, sum_yz = 0;

    for (int i = 0; i < N; ++i) {
        sum_x += X[i]; sum_y += Y[i]; sum_z += Z[i];
        sum_xx += X[i] * X[i]; sum_yy += Y[i] * Y[i]; sum_xy += X[i] * Y[i];
        sum_xz += X[i] * Z[i]; sum_yz += Y[i] * Z[i];
    }

    double A_data[3][3] = {
        {sum_xx, sum_xy, sum_x},
        {sum_xy, sum_yy, sum_y},
        {sum_x,  sum_y,  static_cast<double>(N)}
    };
    double B_data[3] = {sum_xz, sum_yz, sum_z};

    cv::Mat A(3, 3, CV_64F, A_data);
    cv::Mat B(3, 1, CV_64F, B_data);
    cv::Mat model;
    if (!cv::solve(A, B, model, cv::DECOMP_LU)) return false;

    a = model.at<double>(0);
    b = model.at<double>(1);
    c = model.at<double>(2);
    return true;
}

} // anonymous namespace

cv::Mat PhaseDenoise::phaseDenoise(const cv::Mat &phaseMap, double maxDistance,
                                     const cv::Mat &mask)
{
    int m = phaseMap.rows;
    int n = phaseMap.cols;

    bool useMask = !mask.empty();

    std::vector<double> X, Y, Z;
    X.reserve(m * n);
    Y.reserve(m * n);
    Z.reserve(m * n);

    for (int i = 0; i < m; ++i) {
        const float *row = phaseMap.ptr<float>(i);
        const uchar *mRow = useMask ? mask.ptr<uchar>(i) : nullptr;
        for (int j = 0; j < n; ++j) {
            if (useMask && mRow[j] == 0) continue;
            double val = static_cast<double>(row[j]);
            if (std::isnan(val)) continue;
            X.push_back(static_cast<double>(j));
            Y.push_back(static_cast<double>(i));
            Z.push_back(val);
        }
    }

    int totalPoints = static_cast<int>(Z.size());
    if (totalPoints < 3) return phaseMap.clone();

    double a = 0.0, b = 0.0, c = 0.0;

    // ---------- RANSAC + LSQ 平面拟合 ----------
    if (totalPoints >= 10) {
        std::mt19937 rng(42); // 固定种子确保可复现
        std::uniform_int_distribution<int> dist(0, totalPoints - 1);

        constexpr int kMaxIter = 500;
        constexpr int kMinSamples = 3;
        int bestInlierCount = 0;
        double bestA = 0.0, bestB = 0.0, bestC = 0.0;

        for (int iter = 0; iter < kMaxIter; ++iter) {
            int idx[3];
            idx[0] = dist(rng);
            do { idx[1] = dist(rng); } while (idx[1] == idx[0]);
            do { idx[2] = dist(rng); } while (idx[2] == idx[0] || idx[2] == idx[1]);

            double p1[3] = {X[idx[0]], Y[idx[0]], Z[idx[0]]};
            double p2[3] = {X[idx[1]], Y[idx[1]], Z[idx[1]]};
            double p3[3] = {X[idx[2]], Y[idx[2]], Z[idx[2]]};

            double fa, fb, fc;
            if (!fitPlaneFrom3Points(p1, p2, p3, fa, fb, fc)) continue;

            // 统计内点数（正交距离 < maxDistance）
            int inlierCount = 0;
            for (int i = 0; i < totalPoints; ++i) {
                if (pointToPlaneDistance(X[i], Y[i], Z[i], fa, fb, fc) < maxDistance)
                    ++inlierCount;
            }

            if (inlierCount > bestInlierCount) {
                bestInlierCount = inlierCount;
                bestA = fa; bestB = fb; bestC = fc;
            }
        }

        // 用最佳内点集做 LSQ 精化
        if (bestInlierCount >= kMinSamples + 1) {
            std::vector<double> inX, inY, inZ;
            inX.reserve(bestInlierCount);
            inY.reserve(bestInlierCount);
            inZ.reserve(bestInlierCount);
            for (int i = 0; i < totalPoints; ++i) {
                if (pointToPlaneDistance(X[i], Y[i], Z[i], bestA, bestB, bestC) < maxDistance) {
                    inX.push_back(X[i]);
                    inY.push_back(Y[i]);
                    inZ.push_back(Z[i]);
                }
            }
            if (!lsqPlaneFit(inX, inY, inZ, a, b, c)) {
                // LSQ 精化失败（矩阵奇异），回退到 RANSAC 最佳参数
                a = bestA; b = bestB; c = bestC;
            }
        } else {
            // RANSAC 失败，回退到全部点的 LSQ
            if (!lsqPlaneFit(X, Y, Z, a, b, c)) {
                // 全量 LSQ 也失败，使用零平面（不滤除任何点）
                a = 0.0; b = 0.0; c = 0.0;
            }
        }
    } else {
        // 点数太少，直接用 LSQ
        if (!lsqPlaneFit(X, Y, Z, a, b, c)) {
            a = 0.0; b = 0.0; c = 0.0;
        }
    }

    // ---------- 应用阈值过滤 ----------
    cv::Mat result = phaseMap.clone();
    for (int i = 0; i < m; ++i) {
        float *rRow = result.ptr<float>(i);
        const float *pRow = phaseMap.ptr<float>(i);
        const uchar *mRow = useMask ? mask.ptr<uchar>(i) : nullptr;
        for (int j = 0; j < n; ++j) {
            if (useMask && mRow[j] == 0) continue;
            float val = pRow[j];
            if (std::isnan(val)) continue;
            double z_fit = a * j + b * i + c;
            if (std::abs(val - z_fit) > maxDistance) {
                rRow[j] = std::numeric_limits<float>::quiet_NaN();
            }
        }
    }

    return result;
}

double PhaseDenoise::computePhaseVariance(const cv::Mat &phaseMap)
{
    double sum = 0, sumSq = 0;
    int count = 0;
    for (int i = 0; i < phaseMap.rows; ++i) {
        const float* row = phaseMap.ptr<float>(i);
        for (int j = 0; j < phaseMap.cols; ++j) {
            float val = row[j];
            if (std::isnan(val) || std::isinf(val)) continue;
            sum += val;
            sumSq += static_cast<double>(val) * val;
            ++count;
        }
    }
    if (count < 100) return 0.0;
    double mean = sum / count;
    return sumSq / count - mean * mean;
}
