#pragma once

#include <QDialog>
#include "boardConfig.h"
#include "ui_parameterSetting.h"

QT_BEGIN_NAMESPACE
namespace Ui { class CalibrationBoardSettings; }
QT_END_NAMESPACE

class CalibrationBoardSettings : public QDialog
{
    Q_OBJECT

public:
    explicit CalibrationBoardSettings(QWidget* parent = nullptr);
    ~CalibrationBoardSettings();

    // 获取配置
    QString getBoardType() const;
    int getRows() const;
    int getCols() const;
    double getSquareSize() const;
    int getGroupCount() const;
    int getImageIndex() const;

    // 设置配置
    void setBoardType(const QString& type);
    void setRows(int rows);
    void setCols(int cols);
    void setSquareSize(double size);
    void setGroupCount(int count);
    void setImageIndex(int index);
    int getProjectorWidth() const;
    int getProjectorHeight() const;
    void setProjectorWidth(int width);
    void setProjectorHeight(int height);
    int getCameraWidth() const;
    int getCameraHeight() const;
    void setCameraWidth(int width);
    void setCameraHeight(int height);

    double getExposure() const;
    void setExposure(double us);
    double getGain() const;
    void setGain(double db);
    int getStableDelayMs() const;
    void setStableDelayMs(int ms);
    bool getUseStreamFrame() const;
    void setUseStreamFrame(bool use);
    bool getGrayscale() const;
    void setGrayscale(bool use);
    bool getShowAssistRoi() const;
    void setShowAssistRoi(bool show);

    void setConfig(const BoardConfig& cfg);
    BoardConfig getConfig() const;

private slots:
    void on_typeComboBox_currentIndexChanged(int index);
    void onOK();
    void onCancel();

private:
    Ui::CalibrationBoardSettings* ui;

};