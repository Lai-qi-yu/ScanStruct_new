//标定板参数设置窗口

#include "parameterSetting.h"
#include "ui_parameterSetting.h"
#include <QPushButton>

CalibrationBoardSettings::CalibrationBoardSettings(QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::CalibrationBoardSettings)
{
    ui->setupUi(this);
    
    ui->typeComboBox->addItem("棋盘格", "chessboard");
    ui->typeComboBox->addItem("圆点阵列", "asymmetric");

    ui->sizeDoubleSpinBox->setSuffix(" mm");
    ui->sizeDoubleSpinBox->setRange(0.1, 100.0);
    ui->sizeDoubleSpinBox->setSingleStep(0.5);
    ui->groupCountSpinBox->setRange(1, 100);

    setConfig(BoardConfig());

    connect(ui->okButton, &QPushButton::clicked, this, &CalibrationBoardSettings::onOK);
    connect(ui->cancelButton, &QPushButton::clicked, this, &CalibrationBoardSettings::onCancel);
}

CalibrationBoardSettings::~CalibrationBoardSettings()
{
    delete ui;
}

QString CalibrationBoardSettings::getBoardType() const
{
    return ui->typeComboBox->currentData().toString();
}

int CalibrationBoardSettings::getRows() const
{
    return ui->rowsSpinBox->value();
}

int CalibrationBoardSettings::getCols() const
{
    return ui->colsSpinBox->value();
}

double CalibrationBoardSettings::getSquareSize() const
{
    return ui->sizeDoubleSpinBox->value();
}

void CalibrationBoardSettings::setBoardType(const QString &type)
{
    int index = ui->typeComboBox->findData(type);
    if (index != -1)
        ui->typeComboBox->setCurrentIndex(index);
}

void CalibrationBoardSettings::setRows(int rows)
{
    ui->rowsSpinBox->setValue(rows);
}

void CalibrationBoardSettings::setCols(int cols)
{
    ui->colsSpinBox->setValue(cols);
}

void CalibrationBoardSettings::setSquareSize(double size)
{
    ui->sizeDoubleSpinBox->setValue(size);
}

void CalibrationBoardSettings::on_typeComboBox_currentIndexChanged(int index)
{
    QString type = ui->typeComboBox->itemData(index).toString();
    
    // 根据类型调整行数和列数提示
    if (type == "asymmetric") {
        ui->rowsLabel->setText("行数 :");
        ui->colsLabel->setText("列数 :");
    } else if (type == "circle") {
        ui->rowsLabel->setText("行数:");
        ui->colsLabel->setText("列数:");
    } else {
        ui->rowsLabel->setText("行数:");
        ui->colsLabel->setText("列数:");
    }
}

void CalibrationBoardSettings::onOK()
{
    done(QDialog::Accepted);
}

void CalibrationBoardSettings::onCancel()
{
    done(QDialog::Rejected);
}

int CalibrationBoardSettings::getGroupCount() const
{
    return ui->groupCountSpinBox->value();
}

void CalibrationBoardSettings::setGroupCount(int count)
{
    ui->groupCountSpinBox->setValue(count);
}

int CalibrationBoardSettings::getImageIndex() const
{
    return ui->imageIndexSpinBox->value();
}

void CalibrationBoardSettings::setImageIndex(int index)
{
    ui->imageIndexSpinBox->setValue(index);
}


int CalibrationBoardSettings::getProjectorWidth() const
{
    return ui->projectorWidthSpinBox->value();
}

int CalibrationBoardSettings::getProjectorHeight() const
{
    return ui->projectorHeightSpinBox->value();
}

void CalibrationBoardSettings::setProjectorWidth(int width)
{
    ui->projectorWidthSpinBox->setValue(width);
}

void CalibrationBoardSettings::setProjectorHeight(int height)
{
    ui->projectorHeightSpinBox->setValue(height);
}

int CalibrationBoardSettings::getCameraWidth() const
{
    return ui->cameraWidthSpinBox->value();
}

int CalibrationBoardSettings::getCameraHeight() const
{
    return ui->cameraHeightSpinBox->value();
}

void CalibrationBoardSettings::setCameraWidth(int width)
{
    ui->cameraWidthSpinBox->setValue(width);
}

void CalibrationBoardSettings::setCameraHeight(int height)
{
    ui->cameraHeightSpinBox->setValue(height);
}

double CalibrationBoardSettings::getExposure() const
{
    return ui->exposureSpinBox->value();
}

void CalibrationBoardSettings::setExposure(double us)
{
    ui->exposureSpinBox->setValue(static_cast<int>(us));
}

double CalibrationBoardSettings::getGain() const
{
    return ui->gainSpinBox->value();
}

void CalibrationBoardSettings::setGain(double db)
{
    ui->gainSpinBox->setValue(db);
}

int CalibrationBoardSettings::getStableDelayMs() const
{
    return ui->stableDelaySpinBox->value();
}

void CalibrationBoardSettings::setStableDelayMs(int ms)
{
    ui->stableDelaySpinBox->setValue(ms);
}

bool CalibrationBoardSettings::getUseStreamFrame() const
{
    return ui->useStreamFrameCheckBox->isChecked();
}

void CalibrationBoardSettings::setUseStreamFrame(bool use)
{
    ui->useStreamFrameCheckBox->setChecked(use);
}

bool CalibrationBoardSettings::getGrayscale() const
{
    return ui->grayscaleCheckBox->isChecked();
}

void CalibrationBoardSettings::setGrayscale(bool use)
{
    ui->grayscaleCheckBox->setChecked(use);
}

bool CalibrationBoardSettings::getShowAssistRoi() const
{
    return ui->assistRoiCheckBox->isChecked();
}

void CalibrationBoardSettings::setShowAssistRoi(bool show)
{
    ui->assistRoiCheckBox->setChecked(show);
}

void CalibrationBoardSettings::setConfig(const BoardConfig& cfg)
{
    setBoardType(cfg.type);
    setRows(cfg.rows);
    setCols(cfg.cols);
    setSquareSize(cfg.squareSize);
    setGroupCount(cfg.groupCount);
    setImageIndex(cfg.imageIndex);
    setProjectorWidth(cfg.projectorWidth);
    setProjectorHeight(cfg.projectorHeight);
    setCameraWidth(cfg.cameraWidth);
    setCameraHeight(cfg.cameraHeight);
    setExposure(cfg.exposure);
    setGain(cfg.gain);
    setStableDelayMs(cfg.stableDelayMs);
    setUseStreamFrame(cfg.useStreamFrame);
    setGrayscale(cfg.grayscale);
    setShowAssistRoi(cfg.showAssistRoi);
}

BoardConfig CalibrationBoardSettings::getConfig() const
{
    BoardConfig cfg;
    cfg.type = getBoardType();
    cfg.rows = getRows();
    cfg.cols = getCols();
    cfg.squareSize = getSquareSize();
    cfg.groupCount = getGroupCount();
    cfg.imageIndex = getImageIndex();
    cfg.projectorWidth = getProjectorWidth();
    cfg.projectorHeight = getProjectorHeight();
    cfg.cameraWidth = getCameraWidth();
    cfg.cameraHeight = getCameraHeight();
    cfg.exposure = getExposure();
    cfg.gain = getGain();
    cfg.stableDelayMs = getStableDelayMs();
    cfg.useStreamFrame = getUseStreamFrame();
    cfg.grayscale = getGrayscale();
    cfg.showAssistRoi = getShowAssistRoi();
    return cfg;
}