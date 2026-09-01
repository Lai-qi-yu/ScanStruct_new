#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "camera_cal.h"
#include "projector_cal.h"
#include "parameterSetting.h"
#include "reprojectchartwindow.h"
#include "phase_unwrap.h"
#include "detectionPage.h"
#include "captureController.h"
#include "motorDialog.h"
#include "railScanDialog.h"
#include "uiHelpers.h"

#include <algorithm>
#include <cmath>
#include <QFileDialog>
#include <QMessageBox>
#include <QDebug>
#include <QCoreApplication>
#include <QProgressDialog>
#include <QProcess>
#include <QAction>
#include <QKeySequence>
#include <QFileInfo>
#include <QScreen>
#include <QFile>
#include <QPainter>
#include <QPainterPath>
#include <QMouseEvent>
#include <QEvent>
#include <QKeyEvent>
#include <QTimer>
#include <QDir>
#include <QVBoxLayout>
#include <QFormLayout>
#include <QLabel>
#include <QPushButton>
#include <QDoubleSpinBox>
#include <QSettings>
#include <QRegularExpression>
#include <QDialog>
#include <QDialogButtonBox>

namespace {

// 读取批次目录中的 rail_pos.txt（RailScanController 写入的导轨位置元数据）
bool readRailPos(const QString &dir, double *posMm)
{
    QFile f(dir + "/rail_pos.txt");
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
        return false;
    const QString content = QString::fromUtf8(f.readAll());
    static const QRegularExpression re("pos_mm\\s*=\\s*(-?\\d+(?:\\.\\d+)?)");
    const QRegularExpressionMatch m = re.match(content);
    if (!m.hasMatch())
        return false;
    *posMm = m.captured(1).toDouble();
    return true;
}

// 询问导轨方向对应的世界系轴向与符号（决定多位置拼接平移方向）
bool queryRailAxisSettings(QWidget *parent, int *axisIndex, int *sign)
{
    QDialog dlg(parent);
    dlg.setWindowTitle("导轨拼接设置");
    auto *layout = new QVBoxLayout(&dlg);
    auto *form = new QFormLayout();

    auto *cmbAxis = new QComboBox(&dlg);
    cmbAxis->addItem("X");
    cmbAxis->addItem("Y");
    cmbAxis->addItem("Z");
    auto *cmbSign = new QComboBox(&dlg);
    cmbSign->addItem("正 (+)");
    cmbSign->addItem("负 (-)");
    form->addRow("导轨方向对应世界系轴向:", cmbAxis);
    form->addRow("导轨正向符号:", cmbSign);
    layout->addLayout(form);

    auto *labelHint = new QLabel(
        "拼接模型：相机固定、物体沿导轨平移，各位置点云按导轨位移\n"
        "平移到统一坐标系。若合并云出现错位，请更换轴向/符号。", &dlg);
    labelHint->setStyleSheet("color: rgb(80, 80, 80);");
    layout->addWidget(labelHint);

    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    layout->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);

    QSettings settings(QString::fromUtf8("ScanStruct"), QString::fromUtf8("RailMergeSettings"));
    cmbAxis->setCurrentIndex(settings.value("axisIndex", 0).toInt());
    cmbSign->setCurrentIndex(settings.value("signIndex", 0).toInt());

    if (dlg.exec() != QDialog::Accepted)
        return false;

    *axisIndex = cmbAxis->currentIndex();
    *sign = cmbSign->currentIndex() == 0 ? 1 : -1;
    settings.setValue("axisIndex", *axisIndex);
    settings.setValue("signIndex", cmbSign->currentIndex());
    return true;
}

} // namespace


MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , m_camera(new camera_link(this))
    , m_projector(new ProjectorLink(this))
    , m_motor(new MotorLink(this))
    , m_collectionCounter(0)
    , m_cameraConnected(false)
    , m_projectorProjecting(false)
    , m_captureTimer(nullptr)
    , m_currentFlashImage(0)
    , m_totalFlashImages(0)
    , m_batchIndex(1)
    , m_reconstructBatchIndex(1)
    , m_isReconstructCollection(false)
    , m_syncWorker(nullptr)
    , m_captureController(new CaptureController(this))
{
    ui->setupUi(this);
    setWindowIcon(QIcon(":/3D (1)_16x16.ico"));
    ui->stackedWidget->setCurrentIndex(0);  // 默认显示主页面
    loadDetectionSettings();
    syncProjectorLedUiFromConfig();
    connect(ui->btnApplyProjectorLed, &QPushButton::clicked,
            this, &MainWindow::applyProjectorLedCurrents);

    // 初始化检测页面
    m_detectionPage = new DetectionPage(this);
    ui->stackedWidget->addWidget(m_detectionPage);

    connect(m_detectionPage, &DetectionPage::backToMain, this, [this]() {
        m_assistRoiCached = false;
        loadAssistRoiCache();
        ui->stackedWidget->setCurrentIndex(0);
        if (m_assistRoiCached) {
            ui->label_cam->update();
        }
    });
    connect(ui->btnBoardSettings, &QPushButton::clicked, this, &MainWindow::openBoardSettingsDialog);
    connect(ui->btnPraBack, &QPushButton::clicked, this, [this]() {
        ui->stackedWidget->setCurrentIndex(0);
    });
    connect(ui->btnGoToDetection, &QPushButton::clicked, this, &MainWindow::on_btn_detection_clicked);

    // 统一圆角样式
    ui->label_pro->setStyleSheet("border-radius: 10px; background: white;");
    ui->label_cam->setStyleSheet("border-radius: 10px; background: white;");
    ui->text_log->setStyleSheet("border-radius: 10px; background-color: white;");
    ui->label_cam->setMinimumSize(0, 0);
    ui->label_pro->setMinimumSize(0, 0);
    ui->text_log->setMinimumSize(0, 0);

    // 双击相机画面放大/还原（事件在 eventFilter 中处理）
    ui->label_cam->installEventFilter(this);
    ui->label_cam->setAlignment(Qt::AlignCenter);

    // 点击 menu_par 跳转到参数设置页面
    QAction *parAction = new QAction("参数设置", this);
    connect(parAction, &QAction::triggered, this, [this]() {
        refreshProjectorLedUiFromDevice();
        ui->stackedWidget->setCurrentWidget(ui->page_pra);
    });
    ui->menu_par->addAction(parAction);

    // 快捷键：Ctrl+I 导入图片文件夹
    QAction *import = new QAction("选择文件夹", this);
    import->setShortcut(QKeySequence("Ctrl+I"));
    connect(import, &QAction::triggered, this, &MainWindow::onImportImageFolder);
    ui->menu_pic->addAction(import);

    // 点云查看器嵌入到 label_pro 中
    QVBoxLayout *viewerLayout = new QVBoxLayout(ui->label_pro);
    viewerLayout->setContentsMargins(0, 0, 0, 0);
    m_pcViewer = new PointCloudViewer(ui->label_pro);
    viewerLayout->addWidget(m_pcViewer);


    // 相机信号连接
    connect(m_camera, &camera_link::imageReady, this, &MainWindow::updateCameraDisplay);
    connect(m_camera, &camera_link::errorOccurred, this, &MainWindow::handleCameraError);

    // 投影仪信号连接
    connect(m_projector, &ProjectorLink::logMessage, this, [this](const QString &msg){
        ui->text_log->append(msg);
    });
    connect(m_projector, &ProjectorLink::errorOccurred, this, [this](const QString &error){
        ui->text_log->append(QString("[投影仪错误] %1").arg(error));
    });

    // 电机（水平导轨）信号连接
    connect(m_motor, &MotorLink::logMessage, this, [this](const QString &msg){
        ui->text_log->append(QString("[电机] %1").arg(msg));
    });

    m_syncWorker = new SyncWorker(this);
    connect(m_syncWorker, &SyncWorker::collectionFinished, this, &MainWindow::onSyncFinished);
    connect(m_syncWorker, &SyncWorker::log, this, [this](const QString &msg){
        ui->text_log->append(msg);
    });
    connect(m_syncWorker, &SyncWorker::frameCaptured, this, &MainWindow::updateCameraDisplay);
    m_syncWorker->bindDevices(m_projector, m_camera);

    // 导轨扫描控制器（多位置自动采集）
    m_railScan = new RailScanController(this);
    m_railScan->bind(m_motor, m_syncWorker, m_captureController);
    connect(m_railScan, &RailScanController::scanLog, this, [this](const QString &msg){
        ui->text_log->append(QString("[导轨] %1").arg(msg));
    });
    connect(m_railScan, &RailScanController::scanStarted, this, [this]() {
        m_projectorProjecting = true;
        updateCollectButtonsState(true);
    });
    connect(m_railScan, &RailScanController::scanFinished, this,
            [this](bool ok, const QString &summary, int capturedPositions) {
        Q_UNUSED(capturedPositions);
        m_projectorProjecting = false;
        updateCollectButtonsState(false);
        // 扫描已全部结束，此时弹窗安全（SyncWorker 已停）
        if (ok) {
            QMessageBox::information(this, "导轨扫描完成", summary);
        } else {
            QMessageBox::warning(this, "导轨扫描中止",
                QString("%1\n已完成位置的数据保留在各自批次目录中。").arg(summary));
        }
    });

    // 在菜单栏添加"投影仪设置"按钮
    QAction *projSettingsAction = new QAction("投影仪设置", this);
    connect(projSettingsAction, &QAction::triggered, this, &MainWindow::on_btn_proj_settings_clicked);
    ui->menubar->addAction(projSettingsAction);
}

MainWindow::~MainWindow()
{
    if (m_syncWorker) {
        m_syncWorker->stopCollection();
        m_syncWorker->wait();
    }
    delete ui;
}

QString MainWindow::onImportImageFolder()
{
    QString folder = QFileDialog::getExistingDirectory(
        this, "选择图片文件夹", QDir::homePath(), QFileDialog::ShowDirsOnly);

    if (!folder.isEmpty()) {
        ui->text_log->append("当前选择路径：" + folder);
        m_selectedFolder = folder;

        CalibrationBoardSettings dlg(this);
        if (dlg.exec() == QDialog::Accepted) {
            m_boardConfig = dlg.getConfig();
            m_boardConfig.circleColor = "white";
            m_calibrationRoot = m_selectedFolder;

            ui->text_log->append(QString("标定板参数：类型：%1, 行数：%2, 列数：%3, 方格尺寸：%4mm, 组数：%5, 图像索引：%6, 圆点颜色：%7, 投影仪：%8x%9, 相机：%10x%11")
                .arg(m_boardConfig.type).arg(m_boardConfig.rows).arg(m_boardConfig.cols)
                .arg(m_boardConfig.squareSize).arg(m_boardConfig.groupCount).arg(m_boardConfig.imageIndex)
                .arg(m_boardConfig.circleColor).arg(m_boardConfig.projectorWidth).arg(m_boardConfig.projectorHeight)
                .arg(m_boardConfig.cameraWidth).arg(m_boardConfig.cameraHeight));
        } else {
            m_selectedFolder.clear();
            ui->text_log->append("用户取消标定板设置，已清空选择。");
        }
    }
    return folder;
}

void MainWindow::on_btn_pra_clicked()
{
    //ui->stackedWidget->setCurrentWidget(ui->page_pra);
    CalibrationBoardSettings dlg(this);
    dlg.setConfig(m_boardConfig);

    if (dlg.exec() == QDialog::Accepted) {
        m_boardConfig = dlg.getConfig();

        if (m_cameraConnected && m_camera) {
            m_camera->setExposureTime(m_boardConfig.exposure);
            m_camera->setGain(m_boardConfig.gain);
        }

        ui->text_log->append(QString("标定板参数：类型：%1, 行数：%2, 列数：%3, 方格尺寸：%4mm, 组数：%5, 投影仪：%6x%7")
            .arg(m_boardConfig.type).arg(m_boardConfig.rows).arg(m_boardConfig.cols)
            .arg(m_boardConfig.squareSize).arg(m_boardConfig.groupCount)
            .arg(m_boardConfig.projectorWidth).arg(m_boardConfig.projectorHeight));
    }
}

void MainWindow::openBoardSettingsDialog()
{
    CalibrationBoardSettings dlg(this);
    dlg.setConfig(m_boardConfig);

    if (dlg.exec() == QDialog::Accepted) {
        m_boardConfig = dlg.getConfig();

        if (m_cameraConnected && m_camera) {
            m_camera->setExposureTime(m_boardConfig.exposure);
            m_camera->setGain(m_boardConfig.gain);
        }

        ui->text_log->append(QString("标定板参数：类型：%1, 行数：%2, 列数：%3, 方格尺寸：%4mm, 组数：%5, 投影仪：%6x%7")
            .arg(m_boardConfig.type).arg(m_boardConfig.rows).arg(m_boardConfig.cols)
            .arg(m_boardConfig.squareSize).arg(m_boardConfig.groupCount)
            .arg(m_boardConfig.projectorWidth).arg(m_boardConfig.projectorHeight));
    }
}

void MainWindow::syncProjectorLedUiFromConfig()
{
    ui->spProjectorLedRed->setValue(m_boardConfig.ledCurrentRed);
    ui->spProjectorLedGreen->setValue(m_boardConfig.ledCurrentGreen);
    ui->spProjectorLedBlue->setValue(m_boardConfig.ledCurrentBlue);
}

void MainWindow::syncProjectorLedConfigFromUi()
{
    m_boardConfig.ledCurrentRed = ui->spProjectorLedRed->value();
    m_boardConfig.ledCurrentGreen = ui->spProjectorLedGreen->value();
    m_boardConfig.ledCurrentBlue = ui->spProjectorLedBlue->value();
    m_boardConfig.ledCurrent = m_boardConfig.ledCurrentGreen;
}

bool MainWindow::refreshProjectorLedUiFromDevice()
{
    if (!m_projector || !m_projector->isConnected()) {
        qDebug() << "[诊断] 跳过投影仪亮度读回：投影仪未连接";
        return false;
    }

    int red = 0, green = 0, blue = 0;
    if (!m_projector->readLedCurrents(&red, &green, &blue)) {
        qDebug() << "[诊断] 读取投影仪RGB亮度失败，保留当前参数页数值";
        return false;
    }

    m_boardConfig.ledCurrentRed = red;
    m_boardConfig.ledCurrentGreen = green;
    m_boardConfig.ledCurrentBlue = blue;
    m_boardConfig.ledCurrent = green;
    syncProjectorLedUiFromConfig();

    qDebug() << "[诊断] 已用投影仪读回RGB亮度刷新参数页"
             << "red=" << red << "green=" << green << "blue=" << blue;
    return true;
}

void MainWindow::applyProjectorLedCurrents()
{
    syncProjectorLedConfigFromUi();

    if (!m_projector || !m_projector->isConnected()) {
        qDebug() << "[诊断] 投影仪未连接，亮度仅更新到配置"
                 << "red=" << m_boardConfig.ledCurrentRed
                 << "green=" << m_boardConfig.ledCurrentGreen
                 << "blue=" << m_boardConfig.ledCurrentBlue;
        return;
    }

    if (m_projector->applyLedCurrents(
        m_boardConfig.ledCurrentRed,
        m_boardConfig.ledCurrentGreen,
        m_boardConfig.ledCurrentBlue)) {
        refreshProjectorLedUiFromDevice();
    }
}

// 相机连接/断开：初始化 → 启动预览 → 设置曝光/增益
DetectionPage::DetectionSettings MainWindow::currentDetectionSettings() const
{
    DetectionPage::DetectionSettings settings;
    settings.verticalityThresholdDeg = ui->spVerticalityThreshold->value();
    settings.heightDiffThresholdMm = ui->spHeightDiffThreshold->value();
    settings.ringInnerTop = ui->spRingInnerTop->value();
    settings.ringOuterTop = ui->spRingOuterTop->value();
    settings.ringBase = ui->spRingBase->value();
    settings.expandRadius = ui->spExpandRadius->value();
    settings.heightBaseRadius = ui->spHeightBaseRadius->value();
    return settings;
}

void MainWindow::loadDetectionSettings()
{
    QSettings settings(QString::fromUtf8("ScanStruct"), QString::fromUtf8("DetectionSettings"));
    ui->spVerticalityThreshold->setValue(settings.value(QString::fromUtf8("verticalityThresholdDeg"), 1.0).toDouble());
    ui->spHeightDiffThreshold->setValue(settings.value(QString::fromUtf8("heightDiffThresholdMm"), 0.2).toDouble());
    ui->spRingInnerTop->setValue(settings.value(QString::fromUtf8("ringInnerTop"), 15).toInt());
    ui->spRingOuterTop->setValue(settings.value(QString::fromUtf8("ringOuterTop"), 27).toInt());
    ui->spRingBase->setValue(settings.value(QString::fromUtf8("ringBase"), 40).toInt());
    ui->spExpandRadius->setValue(settings.value(QString::fromUtf8("expandRadius"), 40).toInt());
    ui->spHeightBaseRadius->setValue(settings.value(QString::fromUtf8("heightBaseRadius"), 80).toInt());
}

void MainWindow::saveDetectionSettings()
{
    QSettings settings(QString::fromUtf8("ScanStruct"), QString::fromUtf8("DetectionSettings"));
    settings.setValue(QString::fromUtf8("verticalityThresholdDeg"), ui->spVerticalityThreshold->value());
    settings.setValue(QString::fromUtf8("heightDiffThresholdMm"), ui->spHeightDiffThreshold->value());
    settings.setValue(QString::fromUtf8("ringInnerTop"), ui->spRingInnerTop->value());
    settings.setValue(QString::fromUtf8("ringOuterTop"), ui->spRingOuterTop->value());
    settings.setValue(QString::fromUtf8("ringBase"), ui->spRingBase->value());
    settings.setValue(QString::fromUtf8("expandRadius"), ui->spExpandRadius->value());
    settings.setValue(QString::fromUtf8("heightBaseRadius"), ui->spHeightBaseRadius->value());
}

void MainWindow::on_btn_cam_clicked()
{
    if (!m_cameraConnected) {
        ui->text_log->append("正在连接相机...");
        if (!m_camera->initialize()) {
            QMessageBox::warning(this, "警告", "相机初始化失败！");
            ui->text_log->append("相机连接失败！");
            return;
        }
        if (!m_camera->startGrabbing()) {
            QMessageBox::warning(this, "警告", "启动预览流失败！");
            ui->text_log->append("开启预览流失败！");
            return;
        }
        m_cameraConnected = true;
        m_camera->setExposureTime(m_boardConfig.exposure);
        m_camera->setGain(m_boardConfig.gain);
        ui->btn_cam->setText("断开相机");
        ui->text_log->append("相机连接成功，正在实时预览...");
    } else {
        if (m_camEnlarged)
            toggleCameraEnlarge();   // 断开前先把全屏画面还原回主界面
        m_camera->shutdown();
        m_cameraConnected = false;
        ui->btn_cam->setText("连接相机");
        ui->text_log->append("相机已断开连接");
    }
}

// 相机帧显示：将 QImage 缩放后绘制圆角遮罩
void MainWindow::updateCameraDisplay(const QImage& image)
{
    if (image.isNull()) return;
    m_lastCamImage = image;
    // 全屏放大时保持纵横比（黑底留边），嵌入视图沿用拉伸填充
    QPixmap pix = QPixmap::fromImage(image).scaled(
        ui->label_cam->size(),
        m_camEnlarged ? Qt::KeepAspectRatio : Qt::IgnoreAspectRatio,
        Qt::SmoothTransformation);
    int r = m_camEnlarged ? 0 : 10;
    QPixmap rounded(pix.size());
    rounded.fill(Qt::transparent);
    QPainter p(&rounded);
    p.setRenderHint(QPainter::Antialiasing);
    QPainterPath path;
    path.addRoundedRect(0, 0, pix.width(), pix.height(), r, r);
    p.setClipPath(path);
    p.drawPixmap(0, 0, pix);

    if (m_boardConfig.showAssistRoi) {
        if (!m_assistRoiCached) {
            loadAssistRoiCache();
        }
        if (m_assistRoiCached) {
            const double sx = static_cast<double>(pix.width()) / image.width();
            const double sy = static_cast<double>(pix.height()) / image.height();

            auto drawCircle = [&](const DetectionCircle &c, const QColor &color, const QString &label) {
                if (!c.has || c.radius <= 0) return;
                QPointF ctr(c.center.x() * sx, c.center.y() * sy);
                double r = c.radius * sx;
                p.setPen(QPen(color, 2));
                p.setBrush(Qt::NoBrush);
                p.drawEllipse(ctr, r, r);
                p.drawText(ctr + QPointF(r + 4, 4), label);
            };

            for (const auto &c : m_assistRoiCache.verticalityCircles)
                drawCircle(c, QColor(40, 120, 255), QString::fromUtf8("垂直度圆"));
            for (const auto &c : m_assistRoiCache.heightDiffCircles)
                drawCircle(c, QColor(255, 140, 40), QString::fromUtf8("高度差圆"));
        }
    }

    p.end();
    ui->label_cam->setPixmap(rounded);
}

// 双击相机画面：放大为全屏窗口 / 还原回主界面布局
void MainWindow::toggleCameraEnlarge()
{
    if (!m_camEnlarged) {
        m_camEnlarged = true;
        ui->Layout_cam->removeWidget(ui->label_cam);
        ui->label_cam->setWindowFlag(Qt::Window, true);
        ui->label_cam->setStyleSheet("background-color: black;");
        ui->label_cam->showFullScreen();
    } else {
        m_camEnlarged = false;
        ui->label_cam->setWindowState(Qt::WindowNoState);
        ui->label_cam->setWindowFlag(Qt::Window, false);
        ui->Layout_cam->addWidget(ui->label_cam);
        ui->Layout_cam->setStretch(0, 1);
        ui->Layout_cam->setStretch(1, 12);
        ui->label_cam->setStyleSheet("border-radius: 10px; background: white;");
        ui->label_cam->show();
    }
    // 尺寸变化后立即按新尺寸重绘最后一帧
    if (!m_lastCamImage.isNull())
        updateCameraDisplay(m_lastCamImage);
}

bool MainWindow::eventFilter(QObject *watched, QEvent *event)
{
    if (watched == ui->label_cam) {
        const QEvent::Type type = event->type();
        if (type == QEvent::MouseButtonDblClick && m_cameraConnected) {
            toggleCameraEnlarge();
            return true;
        }
        if (type == QEvent::KeyPress && m_camEnlarged
            && static_cast<QKeyEvent *>(event)->key() == Qt::Key_Escape) {
            toggleCameraEnlarge();
            return true;
        }
        // 全屏时通过 Alt+F4 等方式关闭窗口 → 还原回主界面，避免相机画面丢失
        if (type == QEvent::Close && m_camEnlarged) {
            toggleCameraEnlarge();
            return true;
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::handleCameraError(const QString& error)
{
    ui->text_log->append(QString("[相机错误] %1").arg(error));
    if (!m_projectorProjecting) {
        QMessageBox::warning(this, "Camera Error", error);
    }
}

void MainWindow::on_btn_proj_clicked()
{
    ui->text_log->append("开始连接投影仪...");
    if (!m_projector) {
        m_projector = new ProjectorLink(this);
        connect(m_projector, &ProjectorLink::logMessage, this, [this](const QString &msg){
            ui->text_log->append(msg);
        });
        connect(m_projector, &ProjectorLink::errorOccurred, this, [this](const QString &error){
            ui->text_log->append(QString("[投影仪错误] %1").arg(error));
        });
    }

    if (m_projector->isConnected()) {
        m_projector->disconnectProjector();
        ui->btn_proj->setText("连接投影仪");
        ui->text_log->append("投影仪已断开连接");
    } else {
        bool result = m_projector->connectProjector();
        if (result) {
            refreshProjectorLedUiFromDevice();
            ui->btn_proj->setText("断开投影仪");
            ui->text_log->append("投影仪连接成功");
        } else {
            ui->text_log->append("投影仪连接失败");
            QMessageBox::critical(this, "错误", "投影仪连接失败！");
        }
    }
}

void MainWindow::updateCollectButtonsState(bool collecting)
{
    ui->btn_collect->setEnabled(!collecting);
    ui->btn_reconstruct_collect->setEnabled(!collecting);
    ui->btn_stop_collect->setEnabled(collecting);
}

QString MainWindow::calibFolder() const
{
    if (m_selectedFolder.isEmpty()) return {};
    if (QDir(m_selectedFolder + "/01").exists()) return m_selectedFolder;
    QString calib = m_selectedFolder + "/calib";
    if (QDir(calib).exists()) return calib;
    return m_selectedFolder;
}

// 标定采集：投影仪逐张切换条纹图，相机同步抓拍，保存到 calib/XX 目录
void MainWindow::on_btn_collect_clicked()
{
    if (!m_projector || !m_projector->isConnected()) {
        QMessageBox::warning(this, "警告", "投影仪未连接！");
        return;
    }
    if (m_projectorProjecting) {
        QMessageBox::information(this, "提示", "已在投影采集中");
        return;
    }
    if (!m_cameraConnected) {
        QMessageBox::warning(this, "警告", "相机未连接！");
        return;
    }
    if (!m_camera->isGrabbing()) {
        if (!m_camera->startGrabbing()) {
            QMessageBox::warning(this, "警告", "启动相机预览失败！");
            return;
        }
    }
    if (m_selectedFolder.isEmpty()) {
        QMessageBox::warning(this, "警告", "请先选择保存目录！");
        return;
    }

    // 查询Flash中烧录的图片数量
    int flashCount = m_projector->getFlashImageCount();
    ui->text_log->append(QString("getFlashImageCount 返回: %1").arg(flashCount));
    if (flashCount <= 0) {
        QMessageBox::critical(this, "错误",
            QString("Flash中没有图片！(返回值=%1)\n"
                    "可能原因：\n"
                    "1. 烧录后需要断电重启投影仪\n"
                    "2. 固件中Splash地址配置不正确").arg(flashCount));
        return;
    }

    QString batchDir = m_captureController->nextCalibDir(m_selectedFolder);

    m_projectorProjecting = true;
    updateCollectButtonsState(true);

    ui->text_log->append(QString("保存目录: %1").arg(batchDir));

    // 启动同步采集
    CaptureSessionConfig calibConfig;
    calibConfig.flashCount = flashCount;
    calibConfig.dataDir = batchDir;
    calibConfig.exposureUs = static_cast<int>(m_boardConfig.exposure);
    calibConfig.stableDelayMs = m_boardConfig.stableDelayMs;
    calibConfig.ledCurrentRed = m_boardConfig.ledCurrentRed;
    calibConfig.ledCurrentGreen = m_boardConfig.ledCurrentGreen;
    calibConfig.ledCurrentBlue = m_boardConfig.ledCurrentBlue;
    calibConfig.purpose = CapturePurpose::Calibration;
    calibConfig.captureMode = m_boardConfig.useStreamFrame ? CaptureMode::StreamFrame : CaptureMode::SingleFrame;
    calibConfig.grayscale = m_boardConfig.grayscale;
    m_syncWorker->startCollection(calibConfig);

}

// 重建采集：与标定采集逻辑相同，但保存到 reconstruct/XX 目录，完成后不递增标定批次号
void MainWindow::on_btn_reconstruct_collect_clicked()
{
    if (!m_projector || !m_projector->isConnected()) {
        QMessageBox::warning(this, "警告", "投影仪未连接！");
        return;
    }
    if (m_projectorProjecting) {
        QMessageBox::information(this, "提示", "已在投影采集中");
        return;
    }
    if (!m_cameraConnected) {
        QMessageBox::warning(this, "警告", "相机未连接！");
        return;
    }
    if (!m_camera->isGrabbing()) {
        if (!m_camera->startGrabbing()) {
            QMessageBox::warning(this, "警告", "启动相机预览失败！");
            return;
        }
    }
    if (m_selectedFolder.isEmpty()) {
        QMessageBox::warning(this, "警告", "请先选择保存目录！");
        return;
    }

    int flashCount = m_projector->getFlashImageCount();
    ui->text_log->append(QString("getFlashImageCount 返回: %1").arg(flashCount));
    if (flashCount <= 0) {
        QMessageBox::critical(this, "错误",
            QString("Flash中没有图片！(返回值=%1)").arg(flashCount));
        return;
    }

    QString batchDir = m_captureController->nextReconstructDir(m_selectedFolder);

    m_projectorProjecting = true;
    m_isReconstructCollection = true;
    updateCollectButtonsState(true);

    ui->text_log->append(QString("保存目录: %1").arg(batchDir));

    CaptureSessionConfig reconConfig;
    reconConfig.flashCount = flashCount;
    reconConfig.dataDir = batchDir;
    reconConfig.exposureUs = static_cast<int>(m_boardConfig.exposure);
    reconConfig.stableDelayMs = m_boardConfig.stableDelayMs;
    reconConfig.ledCurrentRed = m_boardConfig.ledCurrentRed;
    reconConfig.ledCurrentGreen = m_boardConfig.ledCurrentGreen;
    reconConfig.ledCurrentBlue = m_boardConfig.ledCurrentBlue;
    reconConfig.purpose = CapturePurpose::Reconstruction;
    reconConfig.captureMode = m_boardConfig.useStreamFrame ? CaptureMode::StreamFrame : CaptureMode::SingleFrame;
    reconConfig.grayscale = m_boardConfig.grayscale;
    m_syncWorker->startCollection(reconConfig);

}

// 导轨扫描采集：多位置自动 移动→稳定→采集，每位置存一个批次目录并写 rail_pos.txt
void MainWindow::on_btn_rail_scan_clicked()
{
    if (!m_projector || !m_projector->isConnected()) {
        QMessageBox::warning(this, "警告", "投影仪未连接！");
        return;
    }
    if (m_projectorProjecting) {
        QMessageBox::information(this, "提示", "已在投影采集中");
        return;
    }
    if (!m_cameraConnected) {
        QMessageBox::warning(this, "警告", "相机未连接！");
        return;
    }
    if (!m_camera->isGrabbing()) {
        if (!m_camera->startGrabbing()) {
            QMessageBox::warning(this, "警告", "启动相机预览失败！");
            return;
        }
    }
    if (m_selectedFolder.isEmpty()) {
        QMessageBox::warning(this, "警告", "请先选择保存目录！");
        return;
    }
    if (!m_motor->isOpen()) {
        QMessageBox::warning(this, "警告", "电机串口未连接，请先在【电机控制】中连接！");
        return;
    }

    int flashCount = m_projector->getFlashImageCount();
    ui->text_log->append(QString("getFlashImageCount 返回: %1").arg(flashCount));
    if (flashCount <= 0) {
        QMessageBox::critical(this, "错误",
            QString("Flash中没有图片！(返回值=%1)").arg(flashCount));
        return;
    }

    if (!m_railScanDlg) {
        m_railScanDlg = new RailScanDialog(m_railScan, m_motor, this);
    }
    m_railScanDlg->setCaptureContext(flashCount, m_selectedFolder, m_boardConfig);
    m_railScanDlg->show();
    m_railScanDlg->raise();
    m_railScanDlg->activateWindow();
}

// 手动停止采集：只发停止请求，状态恢复以 worker finished 为准
void MainWindow::on_btn_stop_collect_clicked()
{
    if (!m_projectorProjecting) return;

    ui->text_log->append("=== 用户请求停止采集 ===");
    m_syncWorker->stopCollection();
    ui->btn_stop_collect->setEnabled(false);
}

// 同步采集完成回调 (来自 SyncWorker)
void MainWindow::onSyncFinished(const CaptureResult &result)
{
    // 导轨扫描期间：只记日志并转交扫描控制器，禁止弹窗/复位采集状态（模态框重入老坑）
    if (m_railScan && m_railScan->isActive()) {
        ui->text_log->append(result.success
            ? QString("[导轨] 位置采集完成: %1").arg(result.dataDir)
            : QString("[导轨] 位置采集失败(%1 张): %2").arg(result.capturedCount).arg(result.errorMessage));
        m_railScan->onCaptureFinished(result);
        return;
    }

    bool wasReconstruct = m_isReconstructCollection;
    m_projectorProjecting = false;
    m_isReconstructCollection = false;
    updateCollectButtonsState(false);

    if (result.stoppedByUser) {
        ui->text_log->append(QString("=== 用户停止采集，已采集 %1 张 ===").arg(result.capturedCount));
        return;
    }

    if (result.success) {
        if (wasReconstruct) {
            m_captureController->incrementReconstructBatch();
            QMessageBox::information(this, "采集完成",
                QString("重建采集完成！\n图片已保存到:\n%1").arg(result.dataDir));
        } else {
            m_captureController->incrementCalibBatch();
            QMessageBox::information(this, "采集完成",
                QString("步进采集完成！\n图片已保存到:\n%1").arg(result.dataDir));
        }
    } else {
        QString msg = QString("采集失败 (已采集 %1 张)").arg(result.capturedCount);
        if (!result.errorMessage.isEmpty()) {
            msg += QString(": %1").arg(result.errorMessage);
        }
        ui->text_log->append("=== " + msg + " ===");
        QMessageBox::critical(this, "采集失败", msg);
    }
}

// 清空第一组标定采集目录 (calib/01)，重置批次号
void MainWindow::on_btn_clear_clicked()
{
    if (m_selectedFolder.isEmpty()) {
        QMessageBox::warning(this, "警告", "请先选择保存目录！");
        return;
    }
    QString batch01 = QString("%1/calib/01").arg(m_selectedFolder);
    QDir dir(batch01);
    if (dir.exists()) {
        QStringList bmpFiles = dir.entryList(QStringList() << "*.bmp" << "*.BMP", QDir::Files);
        for (const QString &f : bmpFiles) dir.remove(f);
        ui->text_log->append("已清空 01 目录下的 BMP 文件");
    } else {
        dir.mkpath(batch01);
        ui->text_log->append("创建 01 目录");
    }
    m_captureController->resetCalibBatch();
    ui->text_log->append("批次已重置为 01");
}

// 步进采集定时器超时回调：抓拍当前帧 → 保存为 BMP
void MainWindow::onCaptureTimeout()
{
    if (m_currentFlashImage >= m_totalFlashImages) {
        m_captureTimer->stop();
        m_projectorProjecting = false;
        ui->text_log->append(QString("保存目录: %1").arg(m_captureController->currentDataDir()));
        return;
    }

    QImage image;
    if (m_camera->getImage(image)) {
        QString fileName = QString("%1/%2.bmp").arg(m_captureController->currentDataDir())
            .arg(m_currentFlashImage + 1, 2, 10, QChar('0'));
        if (!image.save(fileName, "BMP")) {
            ui->text_log->append(QString("警告: 图像保存失败 - %1").arg(fileName));
        }
    }
    m_currentFlashImage++;
}

void MainWindow::on_btn_proj_burn_clicked()
{
    if (!m_projector || !m_projector->isConnected()) {
        QMessageBox::warning(this, "警告", "请先连接投影仪！");
        return;
    }
    BurnDialog dlg(m_projector, this);
    dlg.exec();
}

void MainWindow::on_btn_proj_settings_clicked()
{
    if (!m_projector || !m_projector->isConnected()) {
        QMessageBox::warning(this, "警告", "请先连接投影仪！");
        return;
    }
    if (!m_projSettingsDlg) {
        m_projSettingsDlg = new ProjectorSettingsDialog(m_projector, this);
        connect(m_projSettingsDlg, &ProjectorSettingsDialog::ledCurrentsChanged,
                this, [this](int r, int g, int b) {
            m_boardConfig.ledCurrentRed = r;
            m_boardConfig.ledCurrentGreen = g;
            m_boardConfig.ledCurrentBlue = b;
            m_boardConfig.ledCurrent = g;
            syncProjectorLedUiFromConfig();
        });
        connect(m_projSettingsDlg, &ProjectorSettingsDialog::flashImageChanged,
                this, [this](int index) {
            m_currentFlashImage = index;
        });
        connect(m_projSettingsDlg, &QDialog::finished,
                this, &MainWindow::onProjectorSettingsClosed);
    }
    m_projSettingsDlg->show();
    m_projSettingsDlg->raise();
    m_projSettingsDlg->activateWindow();
}

void MainWindow::onProjectorSettingsClosed()
{
    // 非模态对话框关闭后刷新主界面 LED 显示
    refreshProjectorLedUiFromDevice();
}

// 电机（水平导轨）手动控制：连接串口、点动、原点、回零等
void MainWindow::on_btn_motor_clicked()
{
    if (!m_motorDlg) {
        m_motorDlg = new MotorDialog(m_motor, this);
    }
    m_motorDlg->show();
    m_motorDlg->raise();
    m_motorDlg->activateWindow();
}

//===============相机标定===============
void MainWindow::on_btn_cam_cal_clicked()
{
    if (m_selectedFolder.isEmpty()) {
        m_selectedFolder = onImportImageFolder();
        if (m_selectedFolder.isEmpty()) return;
    }
    runCameraCalibration();
}

// 相机标定：读取标定文件夹下的图片，检测非对称圆点，计算内参/畸变
void MainWindow::runCameraCalibration(const QStringList &includeSubDirs)
{
    if (m_selectedFolder.isEmpty()) {
        QMessageBox::warning(this, "警告", "请先选择图片文件夹！");
        return;
    }

    camera_cal *calib = new camera_cal(this);
    m_pendingPreviewNames.clear();
    m_pendingPreviewPaths.clear();
    m_pendingPreviewImages.clear();
    m_pendingCameraPreview = false;
    m_cameraChartShown = false;

    connect(calib, &camera_cal::logMessage, this, [this](const QString &msg){
        ui->text_log->append(msg);
    });
    connect(calib, &camera_cal::previewImages, this, [this](const QStringList &names, const QStringList &paths, const QList<QPixmap> &images){
        // 延迟预览：等重投影图表显示后再展示
        m_pendingPreviewNames = names;
        m_pendingPreviewPaths = paths;
        m_pendingPreviewImages = images;
        m_pendingCameraPreview = true;
        if (m_cameraChartShown) QTimer::singleShot(0, this, &MainWindow::onShowCameraPreviewAfterChart);
    });
    connect(calib, &camera_cal::calibComplete, this, [this](double, const QList<double> &errors, const QStringList &names){
        // 按文件名数字排序重投影误差，生成柱状图
        QList<QPair<QString, double>> pairs;
        for (int i = 0; i < names.size(); ++i) pairs.append({names[i], errors[i]});
        std::sort(pairs.begin(), pairs.end(), [](const auto& a, const auto& b){
            bool okA, okB;
            int ia = a.first.toInt(&okA), ib = b.first.toInt(&okB);
            if (okA && okB) return ia < ib;
            return a.first < b.first;
        });
        QStringList sortedNames; QList<double> sortedErrors;
        for (auto &p : pairs) { sortedNames.append(p.first); sortedErrors.append(p.second); }
        ReprojectChartWindow *chart = new ReprojectChartWindow(this);
        chart->setAttribute(Qt::WA_DeleteOnClose);
        chart->setData(QString("相机标定 - 重投影误差"), sortedNames, sortedErrors);
        chart->show(); chart->raise(); chart->activateWindow();
        QScreen *screen = chart->screen();
        if (screen) {
            QRect sg = screen->availableGeometry();
            chart->move(50, (sg.height() - chart->height()) / 2);
        }
        m_cameraChartShown = true;
        if (m_pendingCameraPreview) QTimer::singleShot(0, this, &MainWindow::onShowCameraPreviewAfterChart);
    });

    int result = calib->start(calibFolder(), m_boardConfig, this, includeSubDirs);
	if (result == 0) QMessageBox::information(this, "标定完成", "相机标定成功！");
        //ui->text_log->append("相机标定成功");
    else QMessageBox::critical(this, "标定完成", "相机标定失败！");
    calib->deleteLater();
}

// 弹出图像预览窗口（多图切换查看）
void MainWindow::onPreviewImages(const QStringList &names, const QStringList &paths, const QList<QPixmap> &images)
{
    if (!imageW) {
        imageW = new imagepreviewwindow(this);
        connect(imageW, &imagepreviewwindow::recalibrateRequested,
                this, &MainWindow::onRecalibrateRequested);
    }
    imageW->setImages(names, paths, images);
    imageW->show(); imageW->raise(); imageW->activateWindow();
    QScreen *screen2 = imageW->screen();
    if (screen2) {
        QRect sg2 = screen2->availableGeometry();
        imageW->move(sg2.width() - imageW->width() - 50, (sg2.height() - imageW->height()) / 2);
    }
}

// 相机标定完成后：先展示重投影误差图表，再展示图像预览窗口
void MainWindow::onShowCameraPreviewAfterChart()
{
    if (!m_pendingCameraPreview || !m_cameraChartShown) return;
    m_pendingCameraPreview = false;
    onPreviewImages(m_pendingPreviewNames, m_pendingPreviewPaths, m_pendingPreviewImages);
    m_pendingPreviewNames.clear();
    m_pendingPreviewPaths.clear();
    m_pendingPreviewImages.clear();
    m_cameraChartShown = false;
}

// 预览窗口中用户勾选/取消图片后请求重新标定
void MainWindow::onRecalibrateRequested(const QStringList &includeSubDirs)
{
    if (imageW) {
        imageW->close();
        imageW = nullptr;
    }
    ui->text_log->append(QString("重新标定：使用 %1 个文件夹").arg(includeSubDirs.size()));
    runCameraCalibration(includeSubDirs);
}

//=============投影仪标定=============
// 投影仪标定：读取相机标定结果 + 角点数据，解相得到投影仪DMD坐标，标定投影仪内参外参
// 前提：必须已完成相机标定 (camera_calib.xml 存在)
void MainWindow::on_btn_pro_cal_clicked()
{
    if (m_selectedFolder.isEmpty()) {
        QMessageBox::warning(this, "警告", "请先导入标定图片文件夹！");
        return;
    }

    // 进度对话框
    QProgressDialog progress(this);
    progress.setWindowTitle(QString::fromUtf8("投影仪标定"));
    progress.setLabelText(QString::fromUtf8("正在检查相机标定文件..."));
    progress.setRange(0, 100);
    progress.setValue(0);
    progress.setMinimumDuration(0);
    progress.setWindowModality(Qt::WindowModal);
    progress.setCancelButton(nullptr);
    UiHelpers::fixProgressDialogPalette(progress);
    progress.show();
    QCoreApplication::processEvents();

    // 检查相机标定结果文件
    QString xmlPath = calibFolder() + "/camera_calib.xml";
    QFileInfo fileInfo(xmlPath);
    if (!fileInfo.exists()) {
        progress.close();
        QMessageBox::warning(this, "警告", "未找到相机标定结果！请先执行\"相机标定\"。");
        return;
    }

    progress.setLabelText(QString::fromUtf8("正在读取相机角点数据..."));
    progress.setValue(5);
    QCoreApplication::processEvents();

    // 从 XML 读取相机图像角点
    std::vector<std::vector<cv::Point2f>> cameraImagePoints;
    cv::FileStorage fs(xmlPath.toStdString(), cv::FileStorage::READ);
    if (!fs.isOpened()) {
        progress.close();
        QMessageBox::critical(this, "错误", "无法打开相机标定文件！");
        return;
    }
    cv::FileNode pointsNode = fs["cameraImagePoints"];
    if (pointsNode.empty()) {
        progress.close();
        fs.release();
        QMessageBox::critical(this, "错误", "XML文件中缺失角点数据！");
        return;
    }
    for (cv::FileNodeIterator it = pointsNode.begin(); it != pointsNode.end(); ++it) {
        std::vector<cv::Point2f> pts;
        (*it) >> pts;
        cameraImagePoints.push_back(pts);
    }
    QStringList successSubDirs;
    cv::FileNode subDirsNode = fs["successSubDirs"];
    if (!subDirsNode.empty()) {
        for (cv::FileNodeIterator it = subDirsNode.begin(); it != subDirsNode.end(); ++it)
            successSubDirs.append(QString::fromStdString((*it).string()));
    }
    fs.release();

    int calibCountFromFile = (int)cameraImagePoints.size();
    qDebug() << "成功读取相机角点数据，包含" << calibCountFromFile << "个标定位姿。";

    progress.setLabelText(QString::fromUtf8("正在启动投影仪标定解相..."));
    progress.setValue(10);
    QCoreApplication::processEvents();

    projector_cal *prj_calib = new projector_cal(this);
    connect(prj_calib, &projector_cal::logMessage, this, [this](const QString &msg){
        ui->text_log->append(msg);
    });
    connect(prj_calib, &projector_cal::calibComplete, this, [this](double, const QList<double> &errors, const QStringList &names){
        // 按文件名数字排序重投影误差，生成柱状图
        QList<QPair<QString, double>> pairs;
        for (int i = 0; i < names.size(); ++i) pairs.append({names[i], errors[i]});
        std::sort(pairs.begin(), pairs.end(), [](const auto& a, const auto& b){
            bool okA, okB;
            int ia = a.first.toInt(&okA), ib = b.first.toInt(&okB);
            if (okA && okB) return ia < ib;
            return a.first < b.first;
        });
        QStringList sortedNames; QList<double> sortedErrors;
        for (auto &p : pairs) { sortedNames.append(p.first); sortedErrors.append(p.second); }
        ReprojectChartWindow *chart = new ReprojectChartWindow(this);
        chart->setAttribute(Qt::WA_DeleteOnClose);
        chart->setData(QString("投影仪标定 - 重投影误差"), sortedNames, sortedErrors);
        chart->show();
        QScreen *screen3 = chart->screen();
        if (screen3) {
            QRect sg3 = screen3->availableGeometry();
            chart->move(50, (sg3.height() - chart->height()) / 2);
        }
    });

    int result = prj_calib->start(calibFolder(), m_boardConfig, cameraImagePoints, successSubDirs, this, &progress);
    progress.close();
    if (result == 0) qDebug() << "投影仪标定完成！";
    else ui->text_log->append("投影仪标定中止或发生错误。");
    prj_calib->deleteLater();
}

//=============标定板重建按钮=============
void MainWindow::on_btn_calib_board_clicked()
{
    if (m_selectedFolder.isEmpty()) {
        ui->text_log->append(QString::fromUtf8("[标定板重建] 请先选择标定文件夹"));
        return;
    }
    showCalibBoardCircleCloud();
}

//=============三维重建按钮=============
// 三维重建：读取 system_calib.xml 获取双目标定矩阵，选择重建数据文件夹，调用重建流水线
// 重建流水线流程: 读图 → 解包裹相位 → 投影仪DMD映射 → 调制滤波 → 三角化 → 采样
void MainWindow::on_btn_restruct_clicked()
{
    if (m_selectedFolder.isEmpty()) {
        QString calibDir = QFileDialog::getExistingDirectory(
            this, QString::fromUtf8("请选择包含标定文件（system_calib.xml 等）的文件夹"), QDir::homePath(), QFileDialog::ShowDirsOnly);
        if (calibDir.isEmpty()) return;
        QString sysCheck = calibDir + "/system_calib.xml";
        if (!QFileInfo::exists(sysCheck))
            sysCheck = calibDir + "/calib/system_calib.xml";
        if (!QFileInfo::exists(sysCheck)) {
            QMessageBox::critical(this, QString::fromUtf8("错误"),
                QString::fromUtf8("所选文件夹中未找到 system_calib.xml！\n请选择包含 camera_calib.xml、projector_imagePoints.xml、system_calib.xml 的标定文件夹。"));
            return;
        }
        m_selectedFolder = calibDir;
    }

    // 加载双目标定结果 (Hc, Hp, Kc, distCoeffs, ...)
    CalibrationData calib;
    if (!calib.loadFromXml(calibFolder() + "/system_calib.xml")) {
        QMessageBox::critical(this, "错误", "无法读取 system_calib.xml 或标定矩阵数据不完整！");
        return;
    }

    // 选择待重建的条纹图像文件夹 (00~23.bmp)
    QString objectFolder = QFileDialog::getExistingDirectory(this, "请选择包含【00~23.bmp】的待重建文件夹", m_selectedFolder, QFileDialog::ShowDirsOnly);
    if (objectFolder.isEmpty()) return;
    m_reconstructionFolder = objectFolder;

    // 配置重建参数
    ReconstructionParams params;
    params.filterType = ui->cmb_filter_type->currentIndex();  // 0=调制滤波 1=直方图
    params.modThreshold = m_boardConfig.modThreshold;         // 调制阈值 (默认0.0)
    params.phaseDenoiseMaxDistance = 30.0;                    // 相位去噪阈值，默认30更宽松
    params.densityPercent = ui->sp_cloud_density->value();    // 点云密度百分比

    // 根据密度百分比计算采样步长: step = sqrt(100/density)
    int cloudPercent = params.densityPercent;
    int stepVal = 1;
    if (cloudPercent < 100) {
        stepVal = static_cast<int>(std::round(std::sqrt(100.0 / cloudPercent)));
        if (stepVal < 1) stepVal = 1;
    }
    ui->text_log->append(QString("点云密度: %1%% (步长=%2)").arg(cloudPercent).arg(stepVal));
    ui->text_log->append(QString("调制阈值: %1").arg(params.modThreshold));

    QProgressDialog progress("正在计算三维点云数据...", "取消", 0, 100, this);
    progress.setWindowModality(Qt::WindowModal);
    UiHelpers::fixProgressDialogPalette(progress);

    auto pipelineProgress = [&](int percent, const QString &msg) {
        progress.setLabelText(msg);
        progress.setValue(percent);
        QCoreApplication::processEvents();
    };

    // 执行重建流水线
    ReconstructionResult res = ReconstructionPipeline::reconstruct(
        calib, objectFolder, params, true, pipelineProgress);

    progress.close();

    if (!res.ok) {
        ui->text_log->append("重建失败：" + res.error);
        QMessageBox::critical(this, "错误", "未解算出有效的三维坐标！");
        return;
    }

    // 缓存重建结果供后续显示/检测使用
    m_phaV = res.phaV;
    m_phaH = res.phaH;
    m_projX = res.projX;
    m_projY = res.projY;
    m_Hc = calib.Hc.clone();
    m_Hp = calib.Hp.clone();
    m_Kc = calib.Kc.clone();
    m_distCoeffs = calib.distCoeffs.clone();
    m_modulation = res.modulation;
    m_prjWidth = calib.prjWidth;
    m_prjHeight = calib.prjHeight;

    m_currentPointCloud = std::move(res.sampledPoints);
    m_pointCloudMap = std::move(res.pointCloudMap);
    m_pointCloudMapWidth = m_pointCloudMap.cols;
    m_pointCloudMapHeight = m_pointCloudMap.rows;
    m_railPositionData.clear();   // 单位置模式，作废旧的多位置数据

    qDebug() << "[MainWindow] 重建完成, sampledPoints:" << m_currentPointCloud.size()
             << "pointCloudMap:" << m_pointCloudMap.cols << "x" << m_pointCloudMap.rows;
}

// 导轨多位置重建：逐批次重建带 rail_pos.txt 的目录，按导轨位移平移后合并成大点云
void MainWindow::on_btn_rail_restruct_clicked()
{
    if (m_selectedFolder.isEmpty()) {
        QString calibDir = QFileDialog::getExistingDirectory(
            this, QString::fromUtf8("请选择包含标定文件（system_calib.xml 等）的文件夹"), QDir::homePath(), QFileDialog::ShowDirsOnly);
        if (calibDir.isEmpty()) return;
        QString sysCheck = calibDir + "/system_calib.xml";
        if (!QFileInfo::exists(sysCheck))
            sysCheck = calibDir + "/calib/system_calib.xml";
        if (!QFileInfo::exists(sysCheck)) {
            QMessageBox::critical(this, QString::fromUtf8("错误"),
                QString::fromUtf8("所选文件夹中未找到 system_calib.xml！"));
            return;
        }
        m_selectedFolder = calibDir;
    }

    CalibrationData calib;
    if (!calib.loadFromXml(calibFolder() + "/system_calib.xml")) {
        QMessageBox::critical(this, "错误", "无法读取 system_calib.xml 或标定矩阵数据不完整！");
        return;
    }

    // 选择 reconstruct 根目录（其下批次子目录须含 rail_pos.txt）
    QString defaultRoot = m_selectedFolder + "/reconstruct";
    QString root = QFileDialog::getExistingDirectory(
        this, QString::fromUtf8("请选择包含多个批次（01、02…含 rail_pos.txt）的 reconstruct 根目录"),
        QDir(defaultRoot).exists() ? defaultRoot : m_selectedFolder, QFileDialog::ShowDirsOnly);
    if (root.isEmpty()) return;

    // 枚举带位置元数据的批次（按目录名数字排序）
    struct RailBatch { QString dir; double posMm; };
    QList<RailBatch> batches;
    const QStringList subdirs = QDir(root).entryList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name);
    for (const QString &name : subdirs) {
        bool numeric = false;
        name.toInt(&numeric);
        if (!numeric) continue;
        const QString batchDir = root + "/" + name;
        double pos = 0.0;
        if (!readRailPos(batchDir, &pos)) {
            ui->text_log->append(QString("[多位置重建] 跳过无 rail_pos.txt 的批次: %1").arg(name));
            continue;
        }
        batches.append({batchDir, pos});
    }
    if (batches.size() < 2) {
        QMessageBox::critical(this, "错误",
            QString::fromUtf8("在所选目录下只找到 %1 个带 rail_pos.txt 的批次，多位置重建至少需要 2 个。\n"
                              "请确认选择的是导轨扫描保存的 reconstruct 根目录。").arg(batches.size()));
        return;
    }

    int axisIndex = 0, sign = 1;
    if (!queryRailAxisSettings(this, &axisIndex, &sign))
        return;
    cv::Point3f axisVec(0, 0, 0);
    if (axisIndex == 0) axisVec.x = 1.0f;
    else if (axisIndex == 1) axisVec.y = 1.0f;
    else axisVec.z = 1.0f;
    axisVec *= static_cast<float>(sign);

    // 重建参数（与单位置重建一致）
    ReconstructionParams params;
    params.filterType = ui->cmb_filter_type->currentIndex();
    params.modThreshold = m_boardConfig.modThreshold;
    params.phaseDenoiseMaxDistance = 30.0;
    params.densityPercent = ui->sp_cloud_density->value();
    int cloudPercent = params.densityPercent;
    int stepVal = 1;
    if (cloudPercent < 100) {
        stepVal = static_cast<int>(std::round(std::sqrt(100.0 / cloudPercent)));
        if (stepVal < 1) stepVal = 1;
    }
    ui->text_log->append(QString("[多位置重建] 点云密度: %1%% (步长=%2), 调制阈值: %3, 批次数: %4")
                              .arg(cloudPercent).arg(stepVal).arg(params.modThreshold)
                              .arg(batches.size()));

    QProgressDialog progress(QString::fromUtf8("多位置重建中（共 %1 个批次）…")
                                 .arg(batches.size()),
                             QString::fromUtf8("取消"), 0, 100, this);
    progress.setWindowModality(Qt::WindowModal);
    UiHelpers::fixProgressDialogPalette(progress);

    std::vector<cv::Point3f> mergedPoints;
    m_railPositionData.clear();
    const double refPos = batches.first().posMm;
    int totalPoints = 0;

    for (int i = 0; i < batches.size(); ++i) {
        if (progress.wasCanceled()) {
            ui->text_log->append("[多位置重建] 用户取消");
            return;
        }
        const QString &batchDir = batches[i].dir;
        progress.setLabelText(QString::fromUtf8("批次 %1/%2：%3")
                                  .arg(i + 1).arg(batches.size()).arg(batchDir));

        auto pipelineProgress = [&](int percent, const QString &msg) {
            progress.setValue((i * 100 + percent) / batches.size());
            progress.setLabelText(msg);
            QCoreApplication::processEvents();
        };

        ReconstructionResult res = ReconstructionPipeline::reconstruct(
            calib, batchDir, params, true, pipelineProgress);
        if (!res.ok) {
            progress.close();
            ui->text_log->append(QString("[多位置重建] 批次 %1 重建失败: %2")
                                     .arg(batchDir).arg(res.error));
            QMessageBox::critical(this, "错误",
                QString::fromUtf8("批次 %1 重建失败：%2").arg(batchDir).arg(res.error));
            return;
        }

        // 平移到统一坐标系（以第一个位置为参考）
        const double delta = -(batches[i].posMm - refPos);
        const cv::Point3f offset = axisVec * static_cast<float>(delta);

        PositionCloudData pd;
        pd.label = QString("位置%1 (%2mm)").arg(i + 1).arg(batches[i].posMm, 0, 'f', 2);
        pd.posMm = batches[i].posMm;
        pd.offset = offset;
        pd.pointCloudMap = res.pointCloudMap;
        pd.whiteImage = QImage(QString("%1/%2.bmp").arg(batchDir)
                                   .arg(m_boardConfig.imageIndex, 2, 10, QChar('0')));
        m_railPositionData.append(pd);

        mergedPoints.reserve(mergedPoints.size() + res.sampledPoints.size());
        for (const cv::Point3f &p : res.sampledPoints)
            mergedPoints.push_back(p + offset);
        totalPoints += static_cast<int>(res.sampledPoints.size());

        ui->text_log->append(QString("[多位置重建] %1 → %2 点（平移 %3mm）")
                                 .arg(pd.label).arg(res.sampledPoints.size())
                                 .arg(delta, 0, 'f', 2));
    }
    progress.setValue(100);
    progress.close();

    m_currentPointCloud = std::move(mergedPoints);
    m_reconstructionFolder = batches.first().dir;

    // 合并点云显示
    if (m_pcViewer) {
        ui->label_pro->clear();
        m_pcViewer->show();
        m_pcViewer->setPointCloud(m_currentPointCloud);
    }
    qDebug() << "[多位置重建] 合并完成, 批次数:" << m_railPositionData.size()
             << "总点数:" << totalPoints;

    QMessageBox::information(this, "多位置重建完成",
        QString::fromUtf8("共合并 %1 个位置，总点数 %2。\n"
                          "请目视检查合并云是否对齐；若有错位请重新执行并更换轴向/符号。\n"
                          "可直接进入【螺栓检测】进行多位置统一检测。")
            .arg(batches.size()).arg(totalPoints));
}

// =========== 统一最小二乘三角化 (相机2D + 投影仪2D) ==========
// Hc[12], Hp[12]: 3x4 投影矩阵按行展开 (row-major)
// 返回 false 表示奇异/无效
bool MainWindow::triangulatePoint(double uc, double vc, double up, double vp,
                                    const double Hc[12], const double Hp[12],
                                    double &X, double &Y, double &Z)
{
    return ReconstructionPipeline::triangulatePoint(uc, vc, up, vp, Hc, Hp, X, Y, Z);
}

// =========== 标定板圆区域点云重建 ===========
void MainWindow::showCalibBoardDistances()
{
    if (m_selectedFolder.isEmpty()) {
        ui->text_log->append(QString::fromUtf8("[标定板验证] 未选择标定文件夹，跳过"));
        return;
    }

    QString camXmlPath = calibFolder() + "/camera_calib.xml";
    QString sysXmlPath = calibFolder() + "/system_calib.xml";
    QString prjXmlPath = calibFolder() + "/projector_imagePoints.xml";

    //if (!QFileInfo::exists(camXmlPath)) {
    //    ui->text_log->append(QString::fromUtf8("[标定板验证] 缺少 camera_calib.xml，跳过"));
    //    return;
    //}
    //if (!QFileInfo::exists(sysXmlPath)) {
    //    ui->text_log->append(QString::fromUtf8("[标定板验证] 缺少 system_calib.xml，跳过"));
    //    return;
    //}
    //if (!QFileInfo::exists(prjXmlPath)) {
    //    ui->text_log->append(QString::fromUtf8("[标定板验证] 缺少 projector_imagePoints.xml，跳过"));
    //    return;
    //}

    cv::FileStorage fsCam(camXmlPath.toStdString(), cv::FileStorage::READ);
    if (!fsCam.isOpened()) return;

    std::vector<std::vector<cv::Point2f>> camPoints;
    cv::FileNode camNode = fsCam["cameraImagePoints"];
    for (auto it = camNode.begin(); it != camNode.end(); ++it) {
        std::vector<cv::Point2f> pts;
        (*it) >> pts;
        camPoints.push_back(pts);
    }
    if (camPoints.empty()) { fsCam.release(); return; }

    int boardRows = m_boardConfig.rows;
    int boardCols = m_boardConfig.cols;
    double squareSize = m_boardConfig.squareSize;
    fsCam.release();

    int totalPts = boardRows * boardCols;

    cv::FileStorage fsPrj(prjXmlPath.toStdString(), cv::FileStorage::READ);
    if (!fsPrj.isOpened()) {
        QMessageBox::critical(this, "注意！", "无法读取 projector_imagePoints.xml");
        ui->text_log->append(QString::fromUtf8("[标定板验证] 无法读取 projector_imagePoints.xml"));
        return;
    }
    std::vector<std::vector<cv::Point2f>> prjPoints;
    cv::FileNode prjNode = fsPrj["prjPoints"];
    for (auto it = prjNode.begin(); it != prjNode.end(); ++it) {
        std::vector<cv::Point2f> pts;
        (*it) >> pts;
        prjPoints.push_back(pts);
    }
    fsPrj.release();

    if (prjPoints.empty()) {
        //ui->text_log->append(QString::fromUtf8("[标定板验证] projector_imagePoints.xml 中无数据"));
        return;
    }
    if (camPoints.size() != prjPoints.size()) {
        //ui->text_log->append(QString::fromUtf8("[标定板验证] 相机和投影仪点数组组数不匹配"));
        return;
    }

    cv::FileStorage fsSys(sysXmlPath.toStdString(), cv::FileStorage::READ);
    if (!fsSys.isOpened()) return;

    cv::Mat Hc, Hp, Kc, distCoeffs;
    fsSys["Hc"] >> Hc; fsSys["Hp"] >> Hp; fsSys["Kc"] >> Kc;
    fsSys["distCoeffs"] >> distCoeffs;
    fsSys.release();

    if (Hc.empty() || Hp.empty() || Kc.empty()) return;
    Hc.convertTo(Hc, CV_64F); Hp.convertTo(Hp, CV_64F);
    Kc.convertTo(Kc, CV_64F);
    if (!distCoeffs.empty()) distCoeffs.convertTo(distCoeffs, CV_64F);
    else distCoeffs = cv::Mat::zeros(1, 5, CV_64F);

    double HcArr[12], HpArr[12];
    for (int i = 0; i < 12; ++i) {
        HcArr[i] = Hc.at<double>(i / 4, i % 4);
        HpArr[i] = Hp.at<double>(i / 4, i % 4);
    }

    int groupIdx = 0;
    bool found = false;
    for (size_t gi = 0; gi < camPoints.size(); gi++) {
        if (camPoints[gi].size() == (size_t)totalPts && prjPoints[gi].size() == (size_t)totalPts) {
            groupIdx = static_cast<int>(gi);
            found = true;
            break;
        }
    }

    QVector<QVector<cv::Point3f>> gridXYZ(boardRows, QVector<cv::Point3f>(boardCols, cv::Point3f(NAN, NAN, NAN)));
    int validCount = 0;

    for (int r = 0; r < boardRows; r++) {
        for (int c = 0; c < boardCols; c++) {
            int idx = r * boardCols + c;
            cv::Point2f camPt = camPoints[groupIdx][idx];
            cv::Point2f prjPt = prjPoints[groupIdx][idx];

            double up = prjPt.x;
            double vp = prjPt.y;
            if (std::isnan(up) || std::isinf(up) || up <= -1e9) continue;
            if (std::isnan(vp) || std::isinf(vp) || vp <= -1e9) continue;

            std::vector<cv::Point2f> pts = {camPt};
            std::vector<cv::Point2f> undist;
            cv::undistortPoints(pts, undist, Kc, distCoeffs, cv::noArray(), Kc);
            if (undist.empty()) continue;

            double uc = undist[0].x;
            double vc = undist[0].y;

            double X, Y, Z;
            if (!triangulatePoint(uc, vc, up, vp, HcArr, HpArr, X, Y, Z)) continue;
            if (Z < -10.0 || Z > 100.0) continue;

            gridXYZ[r][c] = cv::Point3f(static_cast<float>(X), static_cast<float>(Y), static_cast<float>(Z));
            validCount++;
        }
    }

    if (validCount < totalPts / 2) {
        //ui->text_log->append(QString::fromUtf8("[标定板验证] 有效重建点不足 (%1/%2)，跳过").arg(validCount).arg(totalPts));
        return;
    }

    //ui->text_log->append(QString::fromUtf8("[标定板验证] 有效重建点: %1/%2").arg(validCount).arg(totalPts));

    auto *dlg = new CalibBoardHeatmap(this);
    dlg->setData(boardRows, boardCols, squareSize, gridXYZ);
    dlg->show();
}



// 查找第一个可用的标定板图片目录（用于标定板验证/圆形点云提取）
bool MainWindow::loadFirstCalibBoardFolder(QString &boardFolder)
{
    QString camXmlPath = calibFolder() + "/camera_calib.xml";
    cv::FileStorage fsCam(camXmlPath.toStdString(), cv::FileStorage::READ);
    if (!fsCam.isOpened()) {
        ui->text_log->append(QString::fromUtf8("[标定板重建] 无法读取 camera_calib.xml"));
        return false;
    }

    // 优先取 successSubDirs 第一项，否则回退到子目录 "1"
    cv::FileNode subDirsNode = fsCam["successSubDirs"];
    if (!subDirsNode.empty() && subDirsNode.size() > 0) {
        QString subName = QString::fromStdString(subDirsNode[0].string());
        boardFolder = calibFolder() + "/" + subName;
    } else {
        boardFolder = calibFolder() + "/1";
    }
    fsCam.release();

    if (!QDir(boardFolder).exists()) {
        ui->text_log->append(QString::fromUtf8("[标定板重建] 标定板目录不存在: %1").arg(boardFolder));
        return false;
    }

    if (!QFileInfo::exists(boardFolder + "/00.bmp")) {
        ui->text_log->append(QString::fromUtf8("[标定板重建] 目录中缺少 00.bmp: %1").arg(boardFolder));
        return false;
    }

    return true;
}

// 对标定板第一组图片执行稠密重建 (解包裹相位 → DMD映射 → 三角化 → 稠密点云图)
bool MainWindow::reconstructDenseCloud(const QString &boardFolder,
                                        cv::Mat &pointCloudMap,
                                        int &mapWidth, int &mapHeight)
{
    CalibrationData calib;
    if (!calib.loadFromXml(calibFolder() + "/system_calib.xml")) {
        ui->text_log->append(QString::fromUtf8("[标定板重建] 无法读取 system_calib.xml"));
        return false;
    }

    auto pipelineProgress = [this](int /*percent*/, const QString &msg) {
        ui->text_log->append(msg);
    };

    // 调用重建流水线（无采样，保留全分辨率密集点云）
    ReconstructionResult res = ReconstructionPipeline::reconstructDense(
        calib, boardFolder, m_boardConfig.modThreshold, pipelineProgress);

    if (!res.ok) return false;

    pointCloudMap = std::move(res.pointCloudMap);
    mapWidth = pointCloudMap.cols;
    mapHeight = pointCloudMap.rows;

    ui->text_log->append(QString::fromUtf8("[标定板重建] 稠密重建完成, 图像尺寸 %1x%2")
                              .arg(mapWidth).arg(mapHeight));
    return true;
}

// 标定板圆区域点云重建入口：加载目录 → 稠密重建 → 提取圆区域点云 → 显示3D对话框
void MainWindow::showCalibBoardCircleCloud()
{
    QString boardFolder;
    if (!loadFirstCalibBoardFolder(boardFolder)) return;

    qDebug() << "[标定板重建] 第一组标定目录: %1" << boardFolder;

    cv::Mat pointCloudMap;
    int mapWidth = 0, mapHeight = 0;
    if (!reconstructDenseCloud(boardFolder, pointCloudMap, mapWidth, mapHeight)) {
        return;
    }

    BoardCircleCloudData data;
    if (!extractCircleClouds(pointCloudMap, data)) {
        return;
    }

    auto *dlg = new CalibBoardCircleCloudDialog(this);
    dlg->setData(data);
    dlg->show();
}

// 从稠密点云图中提取每个标定板圆区域内的三维点云
// 流程：读取相机角点 + 投影仪角点 → 计算圆心3D坐标 → 估算圆半径 → 圆形掩膜提取点
bool MainWindow::extractCircleClouds(const cv::Mat &pointCloudMap,
                                      BoardCircleCloudData &data)
{
    // 1. 读取相机图像角点 (第一组)
    QString camXmlPath = calibFolder() + "/camera_calib.xml";
    cv::FileStorage fsCam(camXmlPath.toStdString(), cv::FileStorage::READ);
    if (!fsCam.isOpened()) return false;

    std::vector<std::vector<cv::Point2f>> camPoints;
    cv::FileNode camNode = fsCam["cameraImagePoints"];
    for (auto it = camNode.begin(); it != camNode.end(); ++it) {
        std::vector<cv::Point2f> pts;
        (*it) >> pts;
        camPoints.push_back(pts);
    }

    std::vector<cv::Point2f> firstGroupCenters;
    if (!camPoints.empty()) firstGroupCenters = camPoints[0];
    fsCam.release();

    if (firstGroupCenters.empty()) return false;

    int boardRows = m_boardConfig.rows;
    int boardCols = m_boardConfig.cols;
    int totalPts = boardRows * boardCols;

    if ((int)firstGroupCenters.size() != totalPts) return false;

    // 2. 读取双目标定矩阵 (系统标定结果)
    QString sysXmlPath = calibFolder() + "/system_calib.xml";
    cv::FileStorage fsSys(sysXmlPath.toStdString(), cv::FileStorage::READ);
    if (!fsSys.isOpened()) return false;

    cv::Mat Hc, Hp, Kc, distCoeffs;
    fsSys["Hc"] >> Hc; fsSys["Hp"] >> Hp; fsSys["Kc"] >> Kc;
    fsSys["distCoeffs"] >> distCoeffs;
    fsSys.release();

    if (Hc.empty() || Hp.empty() || Kc.empty()) return false;
    Hc.convertTo(Hc, CV_64F); Hp.convertTo(Hp, CV_64F);
    Kc.convertTo(Kc, CV_64F);
    if (!distCoeffs.empty()) distCoeffs.convertTo(distCoeffs, CV_64F);
    else distCoeffs = cv::Mat::zeros(1, 5, CV_64F);

    // 将 3x4 cv::Mat 展开为 double[12] 数组供三角化使用
    double HcArr[12], HpArr[12];
    for (int i = 0; i < 12; ++i) {
        HcArr[i] = Hc.at<double>(i / 4, i % 4);
        HpArr[i] = Hp.at<double>(i / 4, i % 4);
    }

    // 3. 读取投影仪角点 (从 projector_imagePoints.xml 第一组)
    std::vector<cv::Point2f> prjPtsGroup0;
    {
        QString prjXmlPath = calibFolder() + "/projector_imagePoints.xml";
        cv::FileStorage fsP(prjXmlPath.toStdString(), cv::FileStorage::READ);
        if (fsP.isOpened()) {
            cv::FileNode pNode = fsP["prjPoints"];
            if (!pNode.empty() && pNode.size() > 0)
                pNode[0] >> prjPtsGroup0;
            fsP.release();
        }
    }

    // 4. 三角化每个圆心 → 获得圆心3D网格
    QVector<QVector<cv::Point3f>> centerGrid(boardRows, QVector<cv::Point3f>(boardCols, cv::Point3f(NAN, NAN, NAN)));

    for (int r = 0; r < boardRows; r++) {
        for (int c = 0; c < boardCols; c++) {
            int idx = r * boardCols + c;
            cv::Point2f camPt = firstGroupCenters[idx];

            if (idx >= (int)prjPtsGroup0.size()) continue;
            double up = prjPtsGroup0[idx].x;
            double vp = prjPtsGroup0[idx].y;
            if (std::isnan(up) || std::isinf(up) || up <= -1e9) continue;
            if (std::isnan(vp) || std::isinf(vp) || vp <= -1e9) continue;

            // 去畸变
            std::vector<cv::Point2f> pts = {camPt};
            std::vector<cv::Point2f> undist;
            cv::undistortPoints(pts, undist, Kc, distCoeffs, cv::noArray(), Kc);
            if (undist.empty()) continue;

            double uc = undist[0].x;
            double vc = undist[0].y;

            // 最小二乘三角化
            double X, Y, Z;
            if (!triangulatePoint(uc, vc, up, vp, HcArr, HpArr, X, Y, Z)) continue;

            centerGrid[r][c] = cv::Point3f(static_cast<float>(X), static_cast<float>(Y), static_cast<float>(Z));
        }
    }

    // 5. 计算行列间距 (用于精度评估)
    QVector<QVector<double>> rowDist(boardRows, QVector<double>(boardCols - 1, NAN));
    QVector<QVector<double>> colDist(boardRows - 1, QVector<double>(boardCols, NAN));

    for (int r = 0; r < boardRows; r++) {
        for (int c = 0; c < boardCols - 1; c++) {
            const auto &a = centerGrid[r][c];
            const auto &b = centerGrid[r][c + 1];
            if (std::isnan(a.x) || std::isnan(b.x)) continue;
            double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            rowDist[r][c] = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
    }
    for (int r = 0; r < boardRows - 1; r++) {
        for (int c = 0; c < boardCols; c++) {
            const auto &a = centerGrid[r][c];
            const auto &b = centerGrid[r + 1][c];
            if (std::isnan(a.x) || std::isnan(b.x)) continue;
            double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            colDist[r][c] = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
    }

    // 6. 估算每个圆的像素半径 (用于构建圆形掩膜提取点云)
    std::vector<float> circleRadii(boardRows * boardCols, 0.0f);
    for (int r = 0; r < boardRows; r++) {
        for (int c = 0; c < boardCols; c++) {
            int idx = r * boardCols + c;
            float minD = 1e9f;
            if (c + 1 < boardCols) {
                int idxR = r * boardCols + c + 1;
                float dx = firstGroupCenters[idxR].x - firstGroupCenters[idx].x;
                float dy = firstGroupCenters[idxR].y - firstGroupCenters[idx].y;
                minD = std::min(minD, std::sqrt(dx * dx + dy * dy));
            }
            if (r + 1 < boardRows) {
                int idxD = (r + 1) * boardCols + c;
                float dx = firstGroupCenters[idxD].x - firstGroupCenters[idx].x;
                float dy = firstGroupCenters[idxD].y - firstGroupCenters[idx].y;
                minD = std::min(minD, std::sqrt(dx * dx + dy * dy));
            }
            circleRadii[idx] = minD * 0.25f;  // 半径为最短邻距的1/4
        }
    }

    // 7. 用圆形掩膜从稠密点云图中提取每个圆的点云
    int mapRows = pointCloudMap.rows;
    int mapCols = pointCloudMap.cols;

    std::vector<std::vector<cv::Point3f>> circleClouds(boardRows * boardCols);

    for (int r = 0; r < boardRows; r++) {
        for (int c = 0; c < boardCols; c++) {
            int idx = r * boardCols + c;
            float cx = firstGroupCenters[idx].x;
            float cy = firstGroupCenters[idx].y;
            float radius = circleRadii[idx];
            if (radius <= 0.0f) continue;

            // 圆形包围盒
            int xMin = std::max(0, (int)std::ceil(cx - radius));
            int xMax = std::min(mapCols - 1, (int)std::floor(cx + radius));
            int yMin = std::max(0, (int)std::ceil(cy - radius));
            int yMax = std::min(mapRows - 1, (int)std::floor(cy + radius));

            float rSq = radius * radius;

            for (int py = yMin; py <= yMax; py++) {
                for (int px = xMin; px <= xMax; px++) {
                    float dx_px = (float)px - cx;
                    float dy_px = (float)py - cy;
                    if (dx_px * dx_px + dy_px * dy_px > rSq) continue;  // 圆形判断

                    const cv::Vec3f &pt = pointCloudMap.at<cv::Vec3f>(py, px);
                    if (std::isnan(pt[0]) || std::isnan(pt[1]) || std::isnan(pt[2])) continue;

                    circleClouds[idx].emplace_back(pt[0], pt[1], pt[2]);
                }
            }
        }
    }

    // 8. 打包输出数据
    data.rows = boardRows;
    data.cols = boardCols;
    data.squareSize = m_boardConfig.squareSize;
    data.centerGrid = centerGrid;
    data.rowDist = rowDist;
    data.colDist = colDist;
    data.circleCloudPoints = circleClouds;

    int totalCirclePts = 0;
    for (const auto &pts : circleClouds) totalCirclePts += (int)pts.size();
    ui->text_log->append(QString::fromUtf8("[标定板重建] 提取完成, %1个圆, 共%2个三维点")
                             .arg(boardRows * boardCols).arg(totalCirclePts));

    // 行距统计
    {
        double rowSum = 0, rowMaxDev = 0, rowDevSum = 0;
        int rowCnt = 0;
        for (int r = 0; r < boardRows; ++r)
            for (int c = 0; c < boardCols - 1; ++c) {
                double d = rowDist[r][c];
                if (std::isnan(d)) continue;
                rowSum += d; ++rowCnt;
                double dev = std::abs(d - m_boardConfig.squareSize);
                rowDevSum += dev;
                if (dev > rowMaxDev) rowMaxDev = dev;
            }
        if (rowCnt > 0)
            ui->text_log->append(QString::fromUtf8("[标定板重建] 行距(水平): mean=%1 mm, avg_dev=%2 mm, max_dev=%3 mm (%4段)")
                                     .arg(rowSum / rowCnt, 0, 'f', 3)
                                     .arg(rowDevSum / rowCnt, 0, 'f', 3)
                                     .arg(rowMaxDev, 0, 'f', 3).arg(rowCnt));
    }
    // 列距统计
    {
        double colSum = 0, colMaxDev = 0, colDevSum = 0;
        int colCnt = 0;
        for (int r = 0; r < boardRows - 1; ++r)
            for (int c = 0; c < boardCols; ++c) {
                double d = colDist[r][c];
                if (std::isnan(d)) continue;
                colSum += d; ++colCnt;
                double dev = std::abs(d - m_boardConfig.squareSize);
                colDevSum += dev;
                if (dev > colMaxDev) colMaxDev = dev;
            }
        if (colCnt > 0)
            ui->text_log->append(QString::fromUtf8("[标定板重建] 列距(竖直): mean=%1 mm, avg_dev=%2 mm, max_dev=%3 mm (%4段)")
                                     .arg(colSum / colCnt, 0, 'f', 3)
                                     .arg(colDevSum / colCnt, 0, 'f', 3)
                                     .arg(colMaxDev, 0, 'f', 3).arg(colCnt));
    }

    return true;
}

// 显示点云：从 m_pointCloudMap 提取全部有效点 → 渲染
void MainWindow::on_btn_display_clicked()
{
    // 多位置合并模式：直接显示合并点云
    if (m_pointCloudMap.empty() && !m_currentPointCloud.empty() && !m_railPositionData.isEmpty()) {
        if (m_pcViewer) {
            ui->label_pro->clear();
            m_pcViewer->show();
            m_pcViewer->setPointCloud(m_currentPointCloud);
            qDebug() << "[显示] 多位置合并点云:" << m_currentPointCloud.size() << "点";
        } else {
            QMessageBox::critical(this, "错误", "点云显示控件未初始化！");
        }
        return;
    }

    if(m_pointCloudMap.empty()) {
        QMessageBox::warning(this, "提示", "内存中没有点云数据，请先执行\"三维重建\"！");
        return;
    }
    if(m_pcViewer) {
        std::vector<cv::Point3f> allPoints;
        allPoints.reserve(m_pointCloudMap.rows * m_pointCloudMap.cols / 4);
        for (int y = 0; y < m_pointCloudMap.rows; ++y) {
            const cv::Vec3f *row = m_pointCloudMap.ptr<cv::Vec3f>(y);
            for (int x = 0; x < m_pointCloudMap.cols; ++x) {
                const cv::Vec3f &p = row[x];
                if (!std::isnan(p[0]) && !std::isnan(p[1]) && !std::isnan(p[2]) &&
                    !std::isinf(p[0]) && !std::isinf(p[1]) && !std::isinf(p[2])) {
                    allPoints.emplace_back(p[0], p[1], p[2]);
                }
            }
        }

        qDebug() << "[显示] 从pointCloudMap提取全部有效点:" << allPoints.size();

        ui->label_pro->clear();
        m_pcViewer->show();
        m_pcViewer->setPointCloud(allPoints);

        qDebug() << "[显示] 点云渲染完成！共" << allPoints.size() << "点";
    } else {
        QMessageBox::critical(this, "错误", "点云显示控件未初始化！");
    }
}

void MainWindow::on_btn_detection_clicked()
{
    if (!m_detectionPage) return;

    if (m_reconstructionFolder.isEmpty()) {
        QString folder = QFileDialog::getExistingDirectory(
            this,
            QString::fromUtf8("请选择包含 00~24.bmp 的重建采集文件夹"),
            m_selectedFolder.isEmpty() ? QDir::homePath() : m_selectedFolder,
            QFileDialog::ShowDirsOnly);
        if (folder.isEmpty()) return;
        m_reconstructionFolder = folder;
    }

    if (m_selectedFolder.isEmpty()) {
        QString folder = QFileDialog::getExistingDirectory(
            this,
            QString::fromUtf8("请选择包含 system_calib.xml 的标定文件夹"),
            QDir::homePath(),
            QFileDialog::ShowDirsOnly);
        if (folder.isEmpty()) return;
        m_selectedFolder = folder;
        m_calibrationRoot = m_selectedFolder;
    }

    saveDetectionSettings();
    m_detectionPage->setDetectionSettings(currentDetectionSettings());
    m_detectionPage->setContext(m_selectedFolder, m_reconstructionFolder, m_boardConfig);

    if (!m_railPositionData.isEmpty()) {
        m_detectionPage->setMultiPositionData(m_railPositionData);
    } else if (!m_pointCloudMap.empty() && !m_reconstructionFolder.isEmpty()) {
        QString whitePath = QString("%1/%2.bmp")
            .arg(m_reconstructionFolder)
            .arg(m_boardConfig.imageIndex, 2, 10, QChar('0'));
        QImage whiteImg(whitePath);
        if (!whiteImg.isNull()) {
            m_detectionPage->setPointCloudMap(m_pointCloudMap, whiteImg);
        }
    }

    ui->stackedWidget->setCurrentWidget(m_detectionPage);
}

void MainWindow::loadAssistRoiCache()
{
    if (m_calibrationRoot.isEmpty()) return;
    QString path = DetectionRoiConfig::calibPath(m_calibrationRoot);
    DetectionRoiConfig loaded;
    if (DetectionRoiConfig::load(path, &loaded)) {
        m_assistRoiCache = loaded;
        m_assistRoiCached = true;
    }
}
