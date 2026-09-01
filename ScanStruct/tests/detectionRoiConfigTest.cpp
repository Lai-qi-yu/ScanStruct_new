#include "detectionRoiConfig.h"

#include <QCoreApplication>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>

namespace {

bool sameCircle(const DetectionCircle &a, const DetectionCircle &b)
{
    return a.has == b.has
        && std::abs(a.center.x() - b.center.x()) < 0.01
        && std::abs(a.center.y() - b.center.y()) < 0.01
        && std::abs(a.radius - b.radius) < 0.01;
}

bool sameCircleList(const std::vector<DetectionCircle> &a, const std::vector<DetectionCircle> &b)
{
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (!sameCircle(a[i], b[i])) return false;
    }
    return true;
}

int fail(const char *message)
{
    std::cerr << message << "\n";
    return 1;
}

} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);

    QTemporaryDir dir;
    if (!dir.isValid()) return fail("temporary dir is invalid");

    const QString xmlPath = dir.path() + "/detection_roi.xml";

    DetectionRoiConfig missing;
    if (!DetectionRoiConfig::load(xmlPath, &missing)) {
        return fail("missing file should load as an empty config");
    }
    if (!missing.verticalityCircles.empty() || !missing.heightDiffCircles.empty()) {
        return fail("missing file should load as empty circle lists");
    }

    DetectionRoiConfig saved;
    saved.verticalityCircles.push_back({true, QPointF(120.5, 90.3), 45.0f});
    saved.verticalityCircles.push_back({true, QPointF(200.0, 150.0), 30.0f});
    saved.heightDiffCircles.push_back({true, QPointF(300.0, 280.0), 60.0f});
    saved.heightDiffCircles.push_back({true, QPointF(400.0, 100.0), 50.0f});

    QString error;
    if (!DetectionRoiConfig::save(xmlPath, saved, &error)) {
        std::cerr << "save failed: " << error.toStdString() << "\n";
        return 1;
    }

    DetectionRoiConfig loaded;
    if (!DetectionRoiConfig::load(xmlPath, &loaded, &error)) {
        std::cerr << "load failed: " << error.toStdString() << "\n";
        return 1;
    }

    if (!sameCircleList(loaded.verticalityCircles, saved.verticalityCircles)) {
        return fail("verticality circle list did not round-trip");
    }
    if (!sameCircleList(loaded.heightDiffCircles, saved.heightDiffCircles)) {
        return fail("height-diff circle list did not round-trip");
    }

    return 0;
}
