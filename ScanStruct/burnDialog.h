#ifndef BURN_DIALOG_H
#define BURN_DIALOG_H

#include <QDialog>
#include <QStringList>
#include <QFutureWatcher>
#include "projLink.h"

namespace Ui {
class BurnDialog;
}

class BurnDialog : public QDialog
{
    Q_OBJECT

public:
    explicit BurnDialog(ProjectorLink *projector, QWidget *parent = nullptr);
    ~BurnDialog();

private slots:
    void onBrowseBaseFirmware();
    void onBrowseImageDir();
    void onBrowseBinFirmware();
    void onStartBurn();
    void onBurnModeChanged(int index);
    void onBurnProgress(int percent, const QString &stage);
    void onBurnLog(const QString &message);
    void onBurnFinished(bool success, const QString &message);

private:
    QFutureWatcher<bool> *m_burnWatcher = nullptr;
    void refreshImageList();
    void appendLog(const QString &msg);
    bool validateBmpFile(const QString &path, int *width, int *height);
    bool isBinMode() const;
    void startBurnBmp();
    void startBurnBin();
    void resetBurnState();

    Ui::BurnDialog *ui;
    ProjectorLink *m_projector;
    QStringList m_bmpFiles;
    bool m_burning;
};

#endif // BURN_DIALOG_H
