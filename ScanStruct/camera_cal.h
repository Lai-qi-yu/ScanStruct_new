#ifndef CAMERA_CAL_H
#define CAMERA_CAL_H

#include <QObject>
#include <QString>
#include <QWidget>
#include "opencv2/opencv.hpp"
#include <QPixmap>
#include "boardConfig.h"

class camera_cal : public QObject
{
    Q_OBJECT
public:
    explicit camera_cal(QObject *parent = nullptr);
    int start(const QString &imageFolder, const BoardConfig &config, QWidget *parentWidget = nullptr, const QStringList &includeSubDirs = QStringList());

signals:
    void logMessage(const QString &msg);
    void previewImages(const QStringList &names, const QStringList &paths, const QList<QPixmap> &images);
    void calibComplete(double overallRms, const QList<double> &perImageErrors, const QStringList &imageNames);

};

#endif // CAMERA_CAL_H
