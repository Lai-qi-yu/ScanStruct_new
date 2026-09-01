#ifndef MOTORDIALOG_H
#define MOTORDIALOG_H

#include <QDialog>
#include <QTimer>

#include "motorLink.h"

namespace Ui {
class MotorDialog;
}

// 步进电机手动控制对话框：串口连接、状态显示、绝对定位/点动、原点/回零/停止、速度设置
// 非模态；电机连接生命周期归 MainWindow 所有，对话框只引用
class MotorDialog : public QDialog
{
    Q_OBJECT

public:
    explicit MotorDialog(MotorLink *motor, QWidget *parent = nullptr);
    ~MotorDialog();

signals:
    void connectionChanged(bool connected);

private slots:
    void onRefreshPortsClicked();
    void onConnectClicked();
    void onMoveAbsClicked();
    void onJogCwClicked();
    void onJogCcwClicked();
    void onOriginClicked();
    void onHomeClicked();
    void onStopClicked();
    void onApplySpeedClicked();

private:
    void updateConnectionUi();
    void updateStatusUi(const MotorStatus &status);
    void updateMotionUi(bool moving);
    void setMotionControlsEnabled(bool enabled);
    void log(const QString &text);

    Ui::MotorDialog *ui;
    MotorLink *m_motor;
    QTimer *m_statusTimer;   // 连接后周期查询 status
};

#endif // MOTORDIALOG_H
