#ifndef RAILSCANDIALOG_H
#define RAILSCANDIALOG_H

#include <QDialog>

#include "boardConfig.h"
#include "railScanController.h"

namespace Ui {
class RailScanDialog;
}

// 导轨扫描参数 + 进度对话框（非模态，扫描期间不阻塞主界面事件循环）
class RailScanDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RailScanDialog(RailScanController *controller, MotorLink *motor,
                            QWidget *parent = nullptr);
    ~RailScanDialog();

    // 每次打开时由 MainWindow 注入采集上下文（打开按钮里已完成相机/投影仪/Flash 前置检查）
    void setCaptureContext(int flashCount, const QString &rootFolder, const BoardConfig &boardConfig);

private slots:
    void onStartClicked();
    void onStopClicked();
    void updatePositionsPreview();

private:
    void setControlsRunning(bool running);
    void loadSettings();
    void saveSettings();
    void log(const QString &text);

    Ui::RailScanDialog *ui;
    RailScanController *m_controller;
    MotorLink *m_motor;
    int m_flashCount = 0;
    QString m_rootFolder;
    CaptureSessionConfig m_captureBase;
};

#endif // RAILSCANDIALOG_H
