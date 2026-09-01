#include "projectorSettingsDialog.h"
#include "ui_projectorSettingsDialog.h"

#include <QMessageBox>
#include <QDebug>

ProjectorSettingsDialog::ProjectorSettingsDialog(ProjectorLink *projector, QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::ProjectorSettingsDialog)
    , m_projector(projector)
{
    ui->setupUi(this);

    // 非模态窗口、保留标题栏可拖拽
    setWindowFlags(Qt::Window | Qt::WindowStaysOnTopHint);

    connect(ui->btnSwitchPattern, &QPushButton::clicked, this, &ProjectorSettingsDialog::onSwitchPattern);
    connect(ui->btnApplyLed,     &QPushButton::clicked, this, &ProjectorSettingsDialog::onApplyLed);
    connect(ui->btnRefresh,      &QPushButton::clicked, this, &ProjectorSettingsDialog::onRefreshFromDevice);
    connect(ui->btnClose,        &QPushButton::clicked, this, &QDialog::accept);

    // 打开时从设备读取当前状态
    populatePatternRange();
    loadLedFromDevice();
}

ProjectorSettingsDialog::~ProjectorSettingsDialog()
{
    delete ui;
}

void ProjectorSettingsDialog::populatePatternRange()
{
    if (!m_projector || !m_projector->isConnected()) {
        ui->spPatternIndex->setRange(0, 0);
        setStatus("投影仪未连接");
        return;
    }

    int count = m_projector->getFlashImageCount();
    if (count <= 0) {
        ui->spPatternIndex->setRange(0, 0);
        setStatus("无法获取Flash图片数量");
        return;
    }

    ui->spPatternIndex->setRange(0, count - 1);
    ui->spPatternIndex->setValue(m_projector->getCurrentImageIndex());
    setStatus(QString("Flash共%1张图片，当前索引%2").arg(count).arg(m_projector->getCurrentImageIndex()));
}

void ProjectorSettingsDialog::loadLedFromDevice()
{
    if (!m_projector || !m_projector->isConnected()) {
        setStatus("投影仪未连接");
        return;
    }

    int r = 0, g = 0, b = 0;
    if (m_projector->readLedCurrents(&r, &g, &b)) {
        ui->spLedRed->setValue(r);
        ui->spLedGreen->setValue(g);
        ui->spLedBlue->setValue(b);
        setStatus(QString("已读取亮度 R=%1 G=%2 B=%3").arg(r).arg(g).arg(b));
    } else {
        setStatus("读取亮度失败");
    }
}

void ProjectorSettingsDialog::onSwitchPattern()
{
    if (!m_projector || !m_projector->isConnected()) {
        QMessageBox::warning(this, "警告", "投影仪未连接！");
        return;
    }

    int index = ui->spPatternIndex->value();
    qDebug() << "[投影仪设置] 切换图片 index=" << index;

    // 先把 UI 的 LED 值暂存到 ProjectorLink（switchToFlashImage 内部投影启动前会使用）
    int r = ui->spLedRed->value();
    int g = ui->spLedGreen->value();
    int b = ui->spLedBlue->value();
    m_projector->setLedCurrents(r, g, b);

    // 切换图案（内部：总线恢复 → 停止 → 切 Internal Pattern → 设 LED → 写 POT → 启动连续投影）
    if (!m_projector->switchToFlashImage(index)) {
        qDebug() << "[投影仪设置] switchToFlashImage 失败 index=" << index;
        setStatus(QString("切换图片%1失败").arg(index));
        QMessageBox::warning(this, "错误", QString("切换到图片 %1 失败").arg(index));
        return;
    }
    qDebug() << "[投影仪设置] switchToFlashImage 成功 index=" << index;

    // 不再在投影启动后调用 applyLedCurrents——投影启动后再改 LED 会覆盖 Pattern 配置
    emit flashImageChanged(index);
    setStatus(QString("已切换到图片%1").arg(index));
}

void ProjectorSettingsDialog::onApplyLed()
{
    if (!m_projector || !m_projector->isConnected()) {
        QMessageBox::warning(this, "警告", "投影仪未连接！");
        return;
    }

    int r = ui->spLedRed->value();
    int g = ui->spLedGreen->value();
    int b = ui->spLedBlue->value();
    qDebug() << "[投影仪设置] 应用亮度 R=" << r << "G=" << g << "B=" << b;

    if (m_projector->applyLedCurrents(r, g, b)) {
        qDebug() << "[投影仪设置] applyLedCurrents 成功";
        emit ledCurrentsChanged(r, g, b);

        // 读回确认
        int rr = 0, gg = 0, bb = 0;
        if (m_projector->readLedCurrents(&rr, &gg, &bb)) {
            ui->spLedRed->setValue(rr);
            ui->spLedGreen->setValue(gg);
            ui->spLedBlue->setValue(bb);
            setStatus(QString("亮度已应用并读回 R=%1 G=%2 B=%3").arg(rr).arg(gg).arg(bb));
        } else {
            setStatus("亮度已应用，但读回失败");
        }
    } else {
        qDebug() << "[投影仪设置] applyLedCurrents 失败";
        setStatus("亮度应用失败");
        QMessageBox::warning(this, "错误", "亮度应用失败，请检查投影仪连接");
    }
}

void ProjectorSettingsDialog::onRefreshFromDevice()
{
    populatePatternRange();
    loadLedFromDevice();
}

void ProjectorSettingsDialog::setStatus(const QString &msg)
{
    ui->labelStatus->setText(msg);
    qDebug() << "[投影仪设置]" << msg;
}
