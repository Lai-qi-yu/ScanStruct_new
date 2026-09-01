#include "burnDialog.h"
#include "ui_burnDialog.h"
#include <QFileDialog>
#include <QDir>
#include <QFileInfo>
#include <QMessageBox>
#include <QFile>
#include <QTextStream>
#include <QApplication>
#include <QtConcurrent/QtConcurrentRun>
#include <QFutureWatcher>
#include <opencv2/opencv.hpp>

BurnDialog::BurnDialog(ProjectorLink *projector, QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::BurnDialog)
    , m_projector(projector)
    , m_burning(false)
{
    ui->setupUi(this);

    setWindowFlags(windowFlags() & ~Qt::WindowContextHelpButtonHint);

    connect(ui->btn_browseBaseFw, &QPushButton::clicked, this, &BurnDialog::onBrowseBaseFirmware);
    connect(ui->btn_browseImageDir, &QPushButton::clicked, this, &BurnDialog::onBrowseImageDir);
    connect(ui->btn_browseBinFw, &QPushButton::clicked, this, &BurnDialog::onBrowseBinFirmware);
    connect(ui->btn_startBurn, &QPushButton::clicked, this, &BurnDialog::onStartBurn);
    connect(ui->btn_cancel, &QPushButton::clicked, this, &QDialog::close);
    connect(ui->lineEdit_imageDir, &QLineEdit::textChanged, this, &BurnDialog::refreshImageList);
    connect(ui->combo_burnMode, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &BurnDialog::onBurnModeChanged);

    connect(m_projector, &ProjectorLink::burnProgress, this, &BurnDialog::onBurnProgress);
    connect(m_projector, &ProjectorLink::burnLog, this, &BurnDialog::onBurnLog);
    connect(m_projector, &ProjectorLink::burnFinished, this, &BurnDialog::onBurnFinished);

    ui->combo_compression->setCurrentIndex(0);
    ui->label_base_fw->setText("图案数据格式:");
    ui->lineEdit_baseFirmware->setText("自动生成 TI PATN");
    ui->lineEdit_baseFirmware->setReadOnly(true);
    ui->btn_browseBaseFw->setEnabled(false);
    ui->label_compress->setText("编码方式:");
    ui->combo_compression->clear();
    ui->combo_compression->addItem("DLP3010 8-bit Pattern");
    ui->combo_compression->setEnabled(false);
    ui->combo_burnMode->setCurrentIndex(0);
    ui->stackedWidget->setCurrentIndex(0);
}

BurnDialog::~BurnDialog()
{
    delete ui;
}

bool BurnDialog::isBinMode() const
{
    return ui->combo_burnMode->currentIndex() == 1;
}

void BurnDialog::onBurnModeChanged(int index)
{
    ui->stackedWidget->setCurrentIndex(index);
}

void BurnDialog::onBrowseBaseFirmware()
{
    QString path = QFileDialog::getOpenFileName(this, "选择DLP3010图案数据", QString(), "图案数据 (*.bin *.img);;所有文件 (*.*)");
    if (!path.isEmpty()) {
        ui->lineEdit_baseFirmware->setText(path);
    }
}

void BurnDialog::onBrowseBinFirmware()
{
    QString path = QFileDialog::getOpenFileName(this, "选择待烧录固件", QString(), "固件文件 (*.bin *.img);;所有文件 (*.*)");
    if (!path.isEmpty()) {
        ui->lineEdit_binFirmware->setText(path);
    }
}

void BurnDialog::onBrowseImageDir()
{
    QString path = QFileDialog::getExistingDirectory(this, "选择BMP图片目录");
    if (!path.isEmpty()) {
        ui->lineEdit_imageDir->setText(path);
    }
}

bool BurnDialog::validateBmpFile(const QString &path, int *width, int *height)
{
    cv::Mat img = cv::imread(path.toStdString());
    if (img.empty()) return false;
    *width = img.cols;
    *height = img.rows;
    return true;
}

void BurnDialog::refreshImageList()
{
    if (isBinMode()) return;

    ui->listWidget_images->clear();
    m_bmpFiles.clear();

    QString dirPath = ui->lineEdit_imageDir->text().trimmed();
    if (dirPath.isEmpty()) return;

    QDir dir(dirPath);
    QStringList filters;
    filters << "*.bmp" << "*.BMP";
    QStringList files = dir.entryList(filters, QDir::Files, QDir::Name);

    for (const QString &f : files) {
        QString fullPath = dir.absoluteFilePath(f);
        int w = 0, h = 0;
        bool valid = validateBmpFile(fullPath, &w, &h);
        bool sizeOk = (w == 1280 && h == 720);

        QString label;
        if (!valid) {
            label = QString("%1  ✗ 无法读取").arg(f);
        } else if (!sizeOk) {
            label = QString("%1  ✗ 尺寸 %2x%3 (需要1280x720)").arg(f).arg(w).arg(h);
        } else {
            label = QString("%1  ✓ 1280x720").arg(f);
            m_bmpFiles.append(fullPath);
        }

        QListWidgetItem *item = new QListWidgetItem(label);
        item->setForeground(valid && sizeOk ? Qt::darkGreen : Qt::red);
        ui->listWidget_images->addItem(item);
    }

    appendLog(QString("扫描到 %1 个BMP文件，%2 个有效").arg(files.size()).arg(m_bmpFiles.size()));
}

void BurnDialog::appendLog(const QString &msg)
{
    ui->textEdit_log->append(msg);
}

void BurnDialog::onStartBurn()
{
    if (m_burning) return;

    m_burning = true;
    ui->btn_startBurn->setEnabled(false);
    ui->btn_cancel->setText("取消");
    ui->textEdit_log->clear();
    ui->progressBar->setValue(0);
    ui->label_stage->setText("准备中...");

    // H11: 验证在UI线程完成，烧录移到后台线程避免阻塞UI
    const bool binMode = isBinMode();
    if (binMode) {
        startBurnBin();  // 仅验证，不烧录
        if (!m_burning) return;  // 验证失败已resetBurnState
    } else {
        startBurnBmp();  // 仅验证，不烧录
        if (!m_burning) return;  // 验证失败已resetBurnState
    }

    if (!m_burnWatcher) {
        m_burnWatcher = new QFutureWatcher<bool>(this);
        connect(m_burnWatcher, &QFutureWatcher<bool>::finished, this, [this]() {
            const bool success = m_burnWatcher->result();
            if (success) {
                appendLog("烧录完成！");
            } else {
                appendLog("烧录失败！");
            }
            resetBurnState();
        });
    }
    // H11: 在UI线程捕获所有控件值，lambda中禁止访问ui->（跨线程UB）
    const QString binFwPath = ui->lineEdit_binFirmware->text().trimmed();
    const QString baseFwPath = ui->lineEdit_baseFirmware->text().trimmed();
    const int compressionIdx = ui->combo_compression->currentIndex();
    const int compression = (compressionIdx == 1) ? 0 : (compressionIdx == 2) ? 1 : (compressionIdx == 3) ? 4 : 5;
    const QStringList bmpFiles = m_bmpFiles;
    const QString tempFirmwarePath = QApplication::applicationDirPath() + "/temp_firmware.bin";

    m_burnWatcher->setFuture(QtConcurrent::run([this, binMode,
                                                 binFwPath, baseFwPath, compression,
                                                 bmpFiles, tempFirmwarePath]() -> bool {
        if (binMode) {
            return m_projector->uploadFirmware(binFwPath);
        } else {
            if (!m_projector->buildFirmware(baseFwPath, bmpFiles, tempFirmwarePath, compression)) return false;
            bool ok = m_projector->uploadFirmware(tempFirmwarePath);
            QFile::remove(tempFirmwarePath);
            return ok;
        }
    }));
}

void BurnDialog::startBurnBmp()
{
    // H11: 验证保留在UI线程，实际烧录在onStartBurn的QtConcurrent::run中
    if (m_bmpFiles.isEmpty()) {
        QMessageBox::warning(this, "警告", "文件夹中没有有效BMP（1280x720），请先选择正确的图片目录！");
        resetBurnState();
        return;
    }
    appendLog(QString("共 %1 张图片待烧录").arg(m_bmpFiles.size()));
}

void BurnDialog::startBurnBin()
{
    QString binFw = ui->lineEdit_binFirmware->text().trimmed();
    if (binFw.isEmpty()) {
        QMessageBox::warning(this, "警告", "请先选择待烧录固件文件(.bin)！");
        resetBurnState();
        return;
    }
    if (!QFile::exists(binFw)) {
        QMessageBox::warning(this, "警告", "固件文件不存在！");
        resetBurnState();
        return;
    }

    appendLog(QString("待烧录TI PATN图案数据: %1").arg(binFw));
    // H11: 实际烧录移到onStartBurn的QtConcurrent::run中
    appendLog("直接烧录已生成的TI PATN图案数据");
}

void BurnDialog::resetBurnState()
{
    m_burning = false;
    ui->btn_startBurn->setEnabled(true);
    ui->btn_cancel->setText("关闭");
}

void BurnDialog::onBurnProgress(int percent, const QString &stage)
{
    ui->progressBar->setValue(percent);
    ui->label_stage->setText(stage);
}

void BurnDialog::onBurnLog(const QString &message)
{
    appendLog(message);
}

void BurnDialog::onBurnFinished(bool success, const QString &message)
{
    // H11: resetBurnState由QFutureWatcher::finished处理，这里只显示结果对话框
    if (success) {
        QMessageBox::information(this, "成功", message);
    } else {
        QMessageBox::critical(this, "失败", message);
    }
}
