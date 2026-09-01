//

#pragma once

#include <QString>
#include <QStringList>
#include <opencv2/opencv.hpp>
#include <vector>
#include <functional>
#include "boardConfig.h"

struct CalibrationData {
    cv::Mat Hc, Hp, Kc, distCoeffs, Kp;
    int prjWidth = 1280;
    int prjHeight = 720;

    bool loadFromXml(const QString &xmlPath);
};

struct ReconstructionParams {
    std::vector<int> frequencies{70, 64, 59};
    double modThreshold = 0.3;  //调制阈值，低于此值的像素视为无效（信噪比太低）
    double minZ = -20.0;
    double maxZ = 70.0;
    int densityPercent = 100;
    int filterType = 0;     //后处理滤波类型（0=无/1=均值/2=中值等）
    double phaseDenoiseMaxDistance = 30.0; //相位去噪平面距离阈值（默认30更宽松，标定板重建用15）
    cv::Mat validMask;      //指定的有效像素掩码（非空时替代调制阈值判断）
    cv::Rect cropRect;      //非空时裁剪到此区域后再重建（仅限于 ROI 优化路径）
    cv::Size fullImageSize; //cropRect 非空时必须提供原始全图尺寸，用于去畸变映射
    const std::vector<cv::Mat> *preloadedImages = nullptr; //预加载的24张全分辨率图，非空时跳过磁盘读取
};

struct ReconstructionResult {
    bool ok = false;
    QString error;
    cv::Mat pointCloudMap;
    std::vector<cv::Point3f> sampledPoints;

    cv::Mat phaV, phaH;
    cv::Mat projX, projY;
    cv::Mat modulation;
};

struct ReconstructionDiagnostics {
    int total = 0;
    int maskedOut = 0;
    int nanInf = 0;
    int negPhase = 0;
    int lowMod = 0;
    int highPhase = 0;
    int singular = 0;
    int zOutOfRange = 0;
    int valid = 0;
};

struct PhaseBundleResult {
    bool ok = false;
    QString error;
    cv::Mat phaV;
    cv::Mat phaH;
    cv::Mat modulation;
    int width = 0;
    int height = 0;
};

struct TriangulateParams {
    double modThreshold = 0.3;
    double minZ = -20.0;
    double maxZ = 70.0;
    int densityPercent = 100;
    cv::Mat validMask;
    cv::Rect cropRect;      // 若裁剪，传给 triangulate 用于计算去畸变映射表的正确原图尺寸
    cv::Size fullImageSize; // cropRect 非空时原图尺寸
    double maxFrequency = 70.0;  // 最大条纹频率，用于计算 maxPhase 上限（替代硬编码）
};

struct TriangulationResult {
    bool ok = false;
    QString error;
    cv::Mat pointCloudMap;
    std::vector<cv::Point3f> sampledPoints;
    ReconstructionDiagnostics diagnostics;
};

using ProgressCallback = std::function<void(int percent, const QString &msg)>;

class ReconstructionPipeline
{
public:
    static bool triangulatePoint(double uc, double vc, double up, double vp,
                                  const double Hc[12], const double Hp[12],
                                  double &X, double &Y, double &Z);

    static ReconstructionResult reconstruct(
        const CalibrationData &calib,
        const QString &imageFolder,
        const ReconstructionParams &params,
        bool cacheIntermediate,
        ProgressCallback progress = nullptr);

    static ReconstructionResult reconstructDense(
        const CalibrationData &calib,
        const QString &imageFolder,
        double modThreshold,
        ProgressCallback progress = nullptr);

private:
    static void loadPatternGroups(const QString &folder,
                                   const cv::Rect &cropRect,
                                   std::vector<cv::Mat> &imagesV70,
                                   std::vector<cv::Mat> &imagesV64,
                                   std::vector<cv::Mat> &imagesV59,
                                   std::vector<cv::Mat> &imagesH70,
                                   std::vector<cv::Mat> &imagesH64,
                                   std::vector<cv::Mat> &imagesH59);

    static void applyFilter(std::vector<cv::Mat> &images, int filterType);

    static PhaseBundleResult computePhaseBundle(
        const std::vector<cv::Mat> &imagesV70,
        const std::vector<cv::Mat> &imagesV64,
        const std::vector<cv::Mat> &imagesV59,
        const std::vector<cv::Mat> &imagesH70,
        const std::vector<cv::Mat> &imagesH64,
        const std::vector<cv::Mat> &imagesH59,
        const std::vector<int> &frequencies,
        const cv::Mat &phaseMask = cv::Mat(),
        double denoiseMaxDistance = 15.0);

    static void computeProjectedCoordinates(
        const cv::Mat &phaV, const cv::Mat &phaH,
        int prjWidth, int prjHeight,
        double freq,
        cv::Mat &projX, cv::Mat &projY);

    static TriangulationResult triangulatePointCloudMap(
        const CalibrationData &calib,
        const cv::Mat &phaV, const cv::Mat &phaH,
        const cv::Mat &modulation,
        const cv::Mat &projX, const cv::Mat &projY,
        const TriangulateParams &triParams,
        ProgressCallback progress = nullptr);

    static void mat3x4ToArray(const cv::Mat &mat, double arr[12]);
    static void logDiagnostics(const ReconstructionDiagnostics &diag, const CalibrationData &calib,
                               const cv::Mat &phaV, const cv::Mat &phaH, double freq);
};
