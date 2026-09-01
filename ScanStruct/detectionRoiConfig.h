#ifndef DETECTIONROICONFIG_H
#define DETECTIONROICONFIG_H

#include <QPointF>
#include <QString>
#include <vector>

struct DetectionCircle
{
    bool has = false;
    QPointF center;
    float radius = 0.0f;
};

struct DetectionRoiConfig
{
    std::vector<DetectionCircle> verticalityCircles;
    std::vector<DetectionCircle> heightDiffCircles;

    static QString defaultPath(const QString &reconstructionFolder);
    static QString calibPath(const QString &calibrationRoot);
    static bool load(const QString &path, DetectionRoiConfig *config, QString *error = nullptr);
    static bool save(const QString &path, const DetectionRoiConfig &config, QString *error = nullptr);
};

#endif
