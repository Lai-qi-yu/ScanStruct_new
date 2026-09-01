#ifndef PROJECTOR_SETTINGS_DIALOG_H
#define PROJECTOR_SETTINGS_DIALOG_H

#include <QDialog>
#include "projLink.h"

namespace Ui {
class ProjectorSettingsDialog;
}

// 投影仪设置对话框：切换 Flash 图片、设置 RGB 亮度（非模态可拖拽）
// MainWindow 通过信号同步 BoardConfig
class ProjectorSettingsDialog : public QDialog
{
    Q_OBJECT

public:
    explicit ProjectorSettingsDialog(ProjectorLink *projector, QWidget *parent = nullptr);
    ~ProjectorSettingsDialog();

signals:
    void ledCurrentsChanged(int red, int green, int blue);
    void flashImageChanged(int index);

private slots:
    void onSwitchPattern();
    void onApplyLed();
    void onRefreshFromDevice();

private:
    Ui::ProjectorSettingsDialog *ui;
    ProjectorLink *m_projector;
    void populatePatternRange();
    void loadLedFromDevice();
    void setStatus(const QString &msg);
};

#endif // PROJECTOR_SETTINGS_DIALOG_H
