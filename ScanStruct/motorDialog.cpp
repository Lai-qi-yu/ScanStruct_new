#include "motorDialog.h"
#include "ui_motorDialog.h"

#include <QSerialPortInfo>

MotorDialog::MotorDialog(MotorLink *motor, QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::MotorDialog)
    , m_motor(motor)
{
    ui->setupUi(this);
    setAttribute(Qt::WA_DeleteOnClose, false);

    m_statusTimer = new QTimer(this);
    m_statusTimer->setInterval(500);
    connect(m_statusTimer, &QTimer::timeout, m_motor, &MotorLink::requestStatus);

    connect(ui->btnRefreshPorts, &QPushButton::clicked, this, &MotorDialog::onRefreshPortsClicked);
    connect(ui->btnMotorConnect, &QPushButton::clicked, this, &MotorDialog::onConnectClicked);
    connect(ui->btnMotorMoveAbs, &QPushButton::clicked, this, &MotorDialog::onMoveAbsClicked);
    connect(ui->btnMotorJogCw, &QPushButton::clicked, this, &MotorDialog::onJogCwClicked);
    connect(ui->btnMotorJogCcw, &QPushButton::clicked, this, &MotorDialog::onJogCcwClicked);
    connect(ui->btnMotorOrigin, &QPushButton::clicked, this, &MotorDialog::onOriginClicked);
    connect(ui->btnMotorHome, &QPushButton::clicked, this, &MotorDialog::onHomeClicked);
    connect(ui->btnMotorStop, &QPushButton::clicked, this, &MotorDialog::onStopClicked);
    connect(ui->btnMotorApplySpeed, &QPushButton::clicked, this, &MotorDialog::onApplySpeedClicked);
    connect(ui->btnClose, &QPushButton::clicked, this, &QDialog::close);

    connect(m_motor, &MotorLink::connectionChanged, this, [this](bool connected) {
        updateConnectionUi();
        emit connectionChanged(connected);
    });
    connect(m_motor, &MotorLink::statusUpdated, this, &MotorDialog::updateStatusUi);
    connect(m_motor, &MotorLink::commandFinished, this, [this](const QString &cmd, bool ok, const QString &detail) {
        if (!ok)
            log(QString("命令[%1]失败: %2").arg(cmd, detail));
    });
    connect(m_motor, &MotorLink::motionFinished, this, [this](bool ok, double posMm, const QString &error) {
        updateMotionUi(false);
        if (ok) {
            log(QString("运动完成: %1 mm").arg(posMm, 0, 'f', 2));
        } else {
            log(QString("运动失败(%1 mm): %2").arg(posMm, 0, 'f', 2).arg(error));
        }
    });
    connect(m_motor, &MotorLink::logMessage, this, [this](const QString &msg) {
        log(msg);
    });

    onRefreshPortsClicked();
    updateConnectionUi();
    updateMotionUi(false);
}

MotorDialog::~MotorDialog()
{
    m_statusTimer->stop();
    delete ui;
}

void MotorDialog::onRefreshPortsClicked()
{
    ui->cmbMotorPort->clear();
    const auto ports = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo &info : ports) {
        QString item = info.portName();
        if (!info.description().isEmpty())
            item += QString(" - %1").arg(info.description());
        ui->cmbMotorPort->addItem(item, info.portName());
    }
    if (ui->cmbMotorPort->count() == 0) {
        log("未发现可用串口（请检查 USB 转串口连接）");
    }
}

void MotorDialog::onConnectClicked()
{
    if (m_motor->isOpen()) {
        m_statusTimer->stop();
        m_motor->closeMotor();
        return;
    }

    const int idx = ui->cmbMotorPort->currentIndex();
    if (idx < 0) {
        log("请先选择串口");
        return;
    }
    const QString portName = ui->cmbMotorPort->itemData(idx).toString();
    if (m_motor->openMotor(portName)) {
        m_statusTimer->start();
        m_motor->requestStatus();
    }
}

void MotorDialog::onMoveAbsClicked()
{
    if (!m_motor->isOpen()) {
        log("串口未连接");
        return;
    }
    const double mm = ui->spnMotorAbs->value();
    setMotionControlsEnabled(false);
    updateMotionUi(true);
    m_motor->moveAbsolute(mm);
}

void MotorDialog::onJogCwClicked()
{
    if (!m_motor->isOpen()) {
        log("串口未连接");
        return;
    }
    setMotionControlsEnabled(false);
    updateMotionUi(true);
    m_motor->moveRelative(ui->spnMotorRel->value());
}

void MotorDialog::onJogCcwClicked()
{
    if (!m_motor->isOpen()) {
        log("串口未连接");
        return;
    }
    setMotionControlsEnabled(false);
    updateMotionUi(true);
    m_motor->moveRelative(-ui->spnMotorRel->value());
}

void MotorDialog::onOriginClicked()
{
    if (!m_motor->isOpen()) {
        log("串口未连接");
        return;
    }
    m_motor->setOrigin();
    log("已请求把当前位置设为原点(0mm)");
}

void MotorDialog::onHomeClicked()
{
    if (!m_motor->isOpen()) {
        log("串口未连接");
        return;
    }
    setMotionControlsEnabled(false);
    updateMotionUi(true);
    m_motor->goHome();
}

void MotorDialog::onStopClicked()
{
    if (!m_motor->isOpen())
        return;
    m_motor->cancelMotionMonitor(); // 主动停止：不再等待运动完成信号
    m_motor->stopMotor();
    log("已请求停止电机");
    updateMotionUi(false);
}

void MotorDialog::onApplySpeedClicked()
{
    if (!m_motor->isOpen()) {
        log("串口未连接");
        return;
    }
    m_motor->setSpeed(ui->spnMotorSpeed->value());
    log(QString("已请求设置脉冲频率: %1 Hz").arg(ui->spnMotorSpeed->value()));
}

void MotorDialog::updateConnectionUi()
{
    const bool connected = m_motor->isOpen();
    ui->btnMotorConnect->setText(connected ? "断开" : "连接");
    ui->btnMotorConnect->setStyleSheet(connected
        ? "background-color:rgb(160, 90, 40); color:rgb(255,255,255);"
        : "background-color:rgb(95, 107, 152); color:rgb(255,255,255);");
    ui->cmbMotorPort->setEnabled(!connected);
    ui->btnRefreshPorts->setEnabled(!connected);
    setMotionControlsEnabled(connected);
    if (!connected) {
        ui->lblMotorPos->setText("--.-- mm");
        ui->lblMotorSpeed->setText("-- Hz");
        ui->lblMotorState->setText("未连接");
    }
}

void MotorDialog::updateStatusUi(const MotorStatus &status)
{
    ui->lblMotorPos->setText(QString("%1 mm").arg(status.posMm, 0, 'f', 2));
    ui->lblMotorSpeed->setText(QString("%1 Hz").arg(status.speedHz));
    QString state;
    if (status.busy)
        state = "定位运动中";
    else if (status.running)
        state = "连续运行中";
    else
        state = "空闲";
    ui->lblMotorState->setText(QString("%1 (方向:%2)").arg(state, status.dir));
}

void MotorDialog::updateMotionUi(bool moving)
{
    if (moving)
        ui->lblMotorState->setText("运动中...");
    setMotionControlsEnabled(!moving);
}

void MotorDialog::setMotionControlsEnabled(bool enabled)
{
    const bool connected = m_motor->isOpen();
    ui->btnMotorMoveAbs->setEnabled(connected && enabled);
    ui->btnMotorJogCw->setEnabled(connected && enabled);
    ui->btnMotorJogCcw->setEnabled(connected && enabled);
    ui->btnMotorHome->setEnabled(connected && enabled);
}

void MotorDialog::log(const QString &text)
{
    ui->txtMotorLog->appendPlainText(text);
}
