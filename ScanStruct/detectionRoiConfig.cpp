#include "detectionRoiConfig.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QXmlStreamReader>
#include <QXmlStreamWriter>

namespace {

DetectionCircle readCircle(const QXmlStreamAttributes &attrs)
{
    DetectionCircle c;
    c.center = QPointF(attrs.value("cx").toDouble(), attrs.value("cy").toDouble());
    c.radius = attrs.value("r").toFloat();
    if (c.radius > 0.0f) c.has = true;
    return c;
}

void writeCircle(QXmlStreamWriter &writer, const QString &name, const DetectionCircle &c)
{
    writer.writeStartElement(name);
    writer.writeAttribute("cx", QString::number(c.center.x(), 'f', 2));
    writer.writeAttribute("cy", QString::number(c.center.y(), 'f', 2));
    writer.writeAttribute("r", QString::number(c.radius, 'f', 2));
    writer.writeEndElement();
}

void setError(QString *error, const QString &message)
{
    if (error) *error = message;
}

} // namespace

QString DetectionRoiConfig::defaultPath(const QString &reconstructionFolder)
{
    return reconstructionFolder + "/detection_roi.xml";
}

QString DetectionRoiConfig::calibPath(const QString &calibrationRoot)
{
    if (calibrationRoot.isEmpty()) return {};
    if (QDir(calibrationRoot + "/01").exists())
        return calibrationRoot + "/detection_roi.xml";
    return calibrationRoot + "/calib/detection_roi.xml";
}

bool DetectionRoiConfig::load(const QString &path, DetectionRoiConfig *config, QString *error)
{
    if (!config) {
        setError(error, QStringLiteral("config pointer is null"));
        return false;
    }

    *config = DetectionRoiConfig();
    if (!QFileInfo::exists(path)) return true;

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        setError(error, file.errorString());
        return false;
    }

    QXmlStreamReader reader(&file);
    while (!reader.atEnd()) {
        reader.readNext();
        if (!reader.isStartElement()) continue;

        if (reader.name() == QStringLiteral("verticalityCircle")) {
            DetectionCircle c = readCircle(reader.attributes());
            if (c.has) config->verticalityCircles.push_back(c);
        } else if (reader.name() == QStringLiteral("heightDiffCircle")) {
            DetectionCircle c = readCircle(reader.attributes());
            if (c.has) config->heightDiffCircles.push_back(c);
        }
    }

    if (reader.hasError()) {
        setError(error, reader.errorString());
        return false;
    }
    return true;
}

bool DetectionRoiConfig::save(const QString &path, const DetectionRoiConfig &config, QString *error)
{
    const QString parentDir = QFileInfo(path).absolutePath();
    if (!parentDir.isEmpty() && !QDir().mkpath(parentDir)) {
        setError(error, QStringLiteral("无法创建目录：%1").arg(parentDir));
        return false;
    }

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        setError(error, file.errorString());
        return false;
    }

    QXmlStreamWriter writer(&file);
    writer.setAutoFormatting(true);
    writer.writeStartDocument();
    writer.writeStartElement("detectionRois");
    writer.writeAttribute("version", "3");

    for (const DetectionCircle &c : config.verticalityCircles) {
        if (c.has && c.radius > 0) writeCircle(writer, "verticalityCircle", c);
    }
    for (const DetectionCircle &c : config.heightDiffCircles) {
        if (c.has && c.radius > 0) writeCircle(writer, "heightDiffCircle", c);
    }

    writer.writeEndElement();
    writer.writeEndDocument();
    return true;
}
