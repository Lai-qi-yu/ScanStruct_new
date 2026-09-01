#include "railScanDialog.h"
#include "ui_railScanDialog.h"

#include <QDoubleSpinBox>
#include <QSettings>

RailScanDialog::RailScanDialog(RailScanController *controller, MotorLink *motor,
                               QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::RailScanDialog)
    , m_controller(controller)
    , m_motor(motor)
{
    ui->setupUi(this);
    setAttribute(Qt::WA_DeleteOnClose, false);

    connect(ui->btnScanStart, &QPushButton::clicked, this, &RailScanDialog::onStartClicked);
    connect(ui->btnScanStop, &QPushButton::clicked, this, &RailScanDialog::onStopClicked);
    connect(ui->btnClose, &QPushButton::clicked, this, &QDialog::close);

    for (QDoubleSpinBox *sp : { ui->spnScanStart, ui->spnScanEnd, ui->spnScanStep })
        connect(sp, &QDoubleSpinBox::valueChanged, this, &RailScanDialog::updatePositionsPreview);

    connect(m_controller, &RailScanController::scanLog, this, [this](const QString &msg) {
        log(msg);
    });
    connect(m_controller, &RailScanController::scanProgress, this,
            [this](int posIndex, int posTotal, double posMm, const QString &stateText) {
        ui->prgScan->setMaximum(posTotal);
        ui->prgScan->setValue(qMax(0, posIndex - 1));
        ui->lblScanState->setText(QString("[%1/%2] %3mm - %4")
                                      .arg(posIndex).arg(posTotal)
                                      .arg(posMm, 0, 'f', 2).arg(stateText));
    });
    connect(m_controller, &RailScanController::scanStarted, this, [this]() {
        setControlsRunning(true);
        ui->prgScan->setValue(0);
    });
    connect(m_controller, &RailScanController::scanFinished, this,
            [this](bool ok, const QString &summary, int capturedPositions) {
        Q_UNUSED(ok)
        Q_UNUSED(capturedPositions)
        setControlsRunning(false);
        ui->lblScanState->setText(summary);
    });

    loadSettings();
    updatePositionsPreview();
    setControlsRunning(false);
}

RailScanDialog::~RailScanDialog()
{
    saveSettings();
    delete ui;
}

void RailScanDialog::setCaptureContext(int flashCount, const QString &rootFolder,
                                       const BoardConfig &boardConfig)
{
    m_flashCount = flashCount;
    m_rootFolder = rootFolder;

    m_captureBase.flashCount = flashCount;
    m_captureBase.dataDir.clear();
    m_captureBase.exposureUs = static_cast<int>(boardConfig.exposure);
    m_captureBase.stableDelayMs = boardConfig.stableDelayMs;
    m_captureBase.ledCurrentRed = boardConfig.ledCurrentRed;
    m_captureBase.ledCurrentGreen = boardConfig.ledCurrentGreen;
    m_captureBase.ledCurrentBlue = boardConfig.ledCurrentBlue;
    m_captureBase.purpose = CapturePurpose::Reconstruction;
    m_captureBase.captureMode = boardConfig.useStreamFrame
        ? CaptureMode::StreamFrame : CaptureMode::SingleFrame;
    m_captureBase.grayscale = boardConfig.grayscale;
}

void RailScanDialog::onStartClicked()
{
    if (m_controller->isActive())
        return;

    if (!m_motor->isOpen()) {
        log(QString::fromUtf8("电机串口未连接，请先在电机控制中连接"));
        return;
    }
    if (m_flashCount <= 0) {
        log(QString::fromUtf8("投影仪 Flash 中无图片，请先烧录"));
        return;
    }
    if (m_rootFolder.isEmpty()) {
        log(QString::fromUtf8("未选择保存目录"));
        return;
    }

    RailScanConfig cfg;
    cfg.startPosMm = ui->spnScanStart->value();
    cfg.endPosMm = ui->spnScanEnd->value();
    cfg.stepMm = ui->spnScanStep->value();
    cfg.speedHz = ui->spnScanSpeed->value();
    cfg.settleMs = ui->spnSettleMs->value();
    cfg.homeFirst = ui->chkHomeFirst->isChecked();
    cfg.rootFolder = m_rootFolder;
    cfg.captureBase = m_captureBase;

    saveSettings();
    m_controller->start(cfg);
}

void RailScanDialog::onStopClicked()
{
    m_controller->abort();
}

void RailScanDialog::updatePositionsPreview()
{
    const double start = ui->spnScanStart->value();
    const double end = ui->spnScanEnd->value();
    const double step = ui->spnScanStep->value();

    if (end < start || step <= 0.0) {
        ui->lblPositionsPreview->setText(QString::fromUtf8("参数无效：步距需>0 且 结束位置≥起始位置"));
        return;
    }

    QStringList posTexts;
    for (double p = start; p <= end + 1e-6 && posTexts.size() < 12; p += step)
        posTexts << QString::number(p, 'f', 2);
    const int total = posTexts.size();
    QString text = QString::fromUtf8("将采集 %1 个位置: %2").arg(total).arg(posTexts.join(", "));
    if (total >= 12)
        text += QString::fromUtf8(", ...");
    ui->lblPositionsPreview->setText(text);
}

void RailScanDialog::setControlsRunning(bool running)
{
    ui->btnScanStart->setEnabled(!running);
    ui->btnScanStop->setEnabled(running);
    ui->spnScanStart->setEnabled(!running);
    ui->spnScanEnd->setEnabled(!running);
    ui->spnScanStep->setEnabled(!running);
    ui->spnScanSpeed->setEnabled(!running);
    ui->spnSettleMs->setEnabled(!running);
    ui->chkHomeFirst->setEnabled(!running);
}

void RailScanDialog::loadSettings()
{
    QSettings settings(QString::fromUtf8("ScanStruct"), QString::fromUtf8("RailScanSettings"));
    ui->spnScanStart->setValue(settings.value(QString::fromUtf8("startPosMm"), 0.0).toDouble());
    ui->spnScanEnd->setValue(settings.value(QString::fromUtf8("endPosMm"), 100.0).toDouble());
    ui->spnScanStep->setValue(settings.value(QString::fromUtf8("stepMm"), 50.0).toDouble());
    ui->spnScanSpeed->setValue(settings.value(QString::fromUtf8("speedHz"), 800).toInt());
    ui->spnSettleMs->setValue(settings.value(QString::fromUtf8("settleMs"), 500).toInt());
    ui->chkHomeFirst->setChecked(settings.value(QString::fromUtf8("homeFirst"), false).toBool());
}

void RailScanDialog::saveSettings()
{
    QSettings settings(QString::fromUtf8("ScanStruct"), QString::fromUtf8("RailScanSettings"));
    settings.setValue(QString::fromUtf8("startPosMm"), ui->spnScanStart->value());
    settings.setValue(QString::fromUtf8("endPosMm"), ui->spnScanEnd->value());
    settings.setValue(QString::fromUtf8("stepMm"), ui->spnScanStep->value());
    settings.setValue(QString::fromUtf8("speedHz"), ui->spnScanSpeed->value());
    settings.setValue(QString::fromUtf8("settleMs"), ui->spnSettleMs->value());
    settings.setValue(QString::fromUtf8("homeFirst"), ui->chkHomeFirst->isChecked());
}

void RailScanDialog::log(const QString &text)
{
    ui->txtScanLog->appendPlainText(text);
}
