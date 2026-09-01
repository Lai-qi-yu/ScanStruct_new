#include "boltDetection.h"

#include <cmath>
#include <iostream>
#include <vector>
#include <random>

namespace {

int gFailed = 0;

#define ASSERT_TRUE(cond, msg) do { \
    if (!(cond)) { \
        std::cerr << "FAIL: " << msg << "\n"; \
        ++gFailed; \
    } \
} while(0)

#define ASSERT_NEAR(actual, expected, eps, msg) do { \
    if (std::abs((actual) - (expected)) > (eps)) { \
        std::cerr << "FAIL: " << msg << " (expected " << (expected) << ", got " << (actual) << ")\n"; \
        ++gFailed; \
    } \
} while(0)

std::vector<cv::Point3f> makePlane(float z, float tiltX, float tiltY, int gridSize = 5)
{
    std::vector<cv::Point3f> points;
    for (int y = -gridSize; y <= gridSize; ++y) {
        for (int x = -gridSize; x <= gridSize; ++x) {
            points.emplace_back(static_cast<float>(x),
                                static_cast<float>(y),
                                z + tiltX * x + tiltY * y);
        }
    }
    return points;
}

std::vector<cv::Point3f> makeTiltedPlane(float z, float angleDeg, int gridSize = 5)
{
    std::vector<cv::Point3f> points;
    float angleRad = angleDeg * CV_PI / 180.0f;
    float tilt = std::tan(angleRad);
    for (int y = -gridSize; y <= gridSize; ++y) {
        for (int x = -gridSize; x <= gridSize; ++x) {
            points.emplace_back(static_cast<float>(x),
                                static_cast<float>(y),
                                z + tilt * x);
        }
    }
    return points;
}

std::vector<cv::Point3f> addOutliers(const std::vector<cv::Point3f> &base, int count, float outlierDistance)
{
    std::vector<cv::Point3f> points = base;
    std::mt19937 gen(42);
    std::uniform_real_distribution<float> posDist(-5.0f, 5.0f);
    for (int i = 0; i < count; ++i) {
        float x = posDist(gen);
        float y = posDist(gen);
        float z = posDist(gen) + outlierDistance;
        points.emplace_back(x, y, z);
    }
    return points;
}

void testParallelPlanes()
{
    std::cout << "[Test] Parallel planes - verticality should be ~0\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    BoltDetectionInput input;
    input.topPlanePoints = makePlane(1.2f, 0.0f, 0.0f);
    input.basePlanePoints = makePlane(0.0f, 0.0f, 0.0f);
    input.heightMeasurePoints = makePlane(0.3f, 0.0f, 0.0f);

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(result.ok, "Parallel planes: detect should succeed");
    ASSERT_NEAR(result.verticalityDeg, 0.0, 0.001, "Parallel planes: verticality");
    ASSERT_NEAR(result.heightDiffMm, 0.3, 0.001, "Parallel planes: heightDiff");
    ASSERT_NEAR(result.heightInRangePercent, 100.0, 0.001, "Parallel planes: heightInRangePercent");
    ASSERT_TRUE(result.verticalityPass, "Parallel planes: verticalityPass");
    ASSERT_TRUE(!result.heightDiffPass, "Parallel planes: heightDiff should fail (0.3 > 0.2)");
}

void testTiltedPlanes()
{
    std::cout << "[Test] Tilted planes - verticality should match angle\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    const float tiltAngle = 1.0f;
    BoltDetectionInput input;
    input.topPlanePoints = makeTiltedPlane(1.2f, tiltAngle);
    input.basePlanePoints = makePlane(0.0f, 0.0f, 0.0f);
    input.heightMeasurePoints = {};

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(result.ok, "Tilted planes: detect should succeed");
    ASSERT_NEAR(result.verticalityDeg, tiltAngle, 0.15, "Tilted planes: verticality should be close to tilt angle");
    ASSERT_TRUE(!result.verticalityPass, "Tilted planes: verticality should fail (1.0 > 0.5)");
}

void testHeightDiffPass()
{
    std::cout << "[Test] Height diff below threshold - should pass\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    BoltDetectionInput input;
    input.topPlanePoints = makePlane(1.2f, 0.0f, 0.0f);
    input.basePlanePoints = makePlane(0.0f, 0.0f, 0.0f);
    input.heightMeasurePoints = makePlane(0.1f, 0.0f, 0.0f);

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(result.ok, "Height diff pass: detect should succeed");
    ASSERT_TRUE(result.heightDiffPass, "Height diff should pass (0.1 < 0.2)");
}

void testHeightDiffFail()
{
    std::cout << "[Test] Height diff above threshold - should fail\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    BoltDetectionInput input;
    input.topPlanePoints = makePlane(1.2f, 0.0f, 0.0f);
    input.basePlanePoints = makePlane(0.0f, 0.0f, 0.0f);
    input.heightMeasurePoints = makePlane(0.5f, 0.0f, 0.0f);

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(result.ok, "Height diff fail: detect should succeed");
    ASSERT_TRUE(!result.heightDiffPass, "Height diff should fail (0.5 > 0.2)");
}

void testInsufficientPoints()
{
    std::cout << "[Test] Insufficient points - should fail gracefully\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    BoltDetectionInput input;
    input.topPlanePoints = {cv::Point3f(0, 0, 1), cv::Point3f(1, 0, 1)};
    input.basePlanePoints = {cv::Point3f(0, 0, 0), cv::Point3f(1, 0, 0)};
    input.heightMeasurePoints = {};

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(!result.ok, "Insufficient points: detect should fail");
}

void testWithOutliers()
{
    std::cout << "[Test] Planes with outliers - SOR should filter\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    auto baseTop = makePlane(1.2f, 0.0f, 0.0f, 6);
    auto baseBase = makePlane(0.0f, 0.0f, 0.0f, 6);
    auto topWithOutliers = addOutliers(baseTop, 15, 50.0f);
    auto baseWithOutliers = addOutliers(baseBase, 15, -50.0f);

    BoltDetectionInput input;
    input.topPlanePoints = topWithOutliers;
    input.basePlanePoints = baseWithOutliers;
    input.heightMeasurePoints = {};

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(result.ok, "With outliers: detect should succeed");
    ASSERT_NEAR(result.verticalityDeg, 0.0, 0.1, "With outliers: verticality should still be ~0");
    ASSERT_TRUE(result.verticalityPass, "With outliers: verticality should pass");
}

void testEmptyHeightMeasure()
{
    std::cout << "[Test] Empty height measure points - verticality only\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    BoltDetectionInput input;
    input.topPlanePoints = makePlane(1.2f, 0.0f, 0.0f);
    input.basePlanePoints = makePlane(0.0f, 0.0f, 0.0f);
    input.heightMeasurePoints = {};

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(result.ok, "Empty height measure: detect should succeed");
    ASSERT_NEAR(result.heightDiffMm, 0.0, 0.001, "Empty height measure: heightDiff should be 0");
}

void testHeightDiffAllOutliersFalseAccept()
{
    std::cout << "[Test] All height points beyond outlier threshold - should NG not pass\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;
    params.heightOutlierThresholdMm = 2.0;

    BoltDetectionInput input;
    input.topPlanePoints = makePlane(1.2f, 0.0f, 0.0f);
    input.basePlanePoints = makePlane(0.0f, 0.0f, 0.0f);
    // All height points at z=5.0, distance to basePlane(z=0) = 5.0 > outlierThreshold 2.0
    input.heightMeasurePoints = makePlane(5.0f, 0.0f, 0.0f);

    const BoltDetectionResult result = BoltDetection::detect(input, params);
    ASSERT_TRUE(result.ok, "All outliers: detect should succeed");
    ASSERT_TRUE(!result.heightDiffPass, "All outliers: heightDiff should NOT pass (was false-accept bug S6)");
}

void testSinglePlaneDetect()
{
    std::cout << "[Test] Single plane points - legacy detect\n";
    BoltDetectionParams params;
    params.verticalityThresholdDeg = 0.5;
    params.heightDiffThresholdMm = 0.2;

    auto points = makePlane(0.0f, 0.0f, 0.0f);
    const BoltDetectionResult result = BoltDetection::detect(points, params);
    ASSERT_TRUE(result.ok, "Single plane: detect should succeed");
    ASSERT_NEAR(result.verticalityDeg, 90.0, 0.001, "Single plane: PCA axis lies in xy plane, angle to Z should be ~90");
}

} // namespace

int main()
{
    testParallelPlanes();
    testTiltedPlanes();
    testHeightDiffPass();
    testHeightDiffFail();
    testInsufficientPoints();
    testWithOutliers();
    testEmptyHeightMeasure();
    testSinglePlaneDetect();

    testHeightDiffAllOutliersFalseAccept();
    if (gFailed == 0) {
        std::cout << "All tests passed.\n";
        return 0;
    } else {
        std::cerr << gFailed << " test(s) failed.\n";
        return 1;
    }
}
