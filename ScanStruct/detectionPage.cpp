#include "detectionPage.h"
#include "ui_detectionPage.h"

#include "detectionRoiConfig.h"
#include "detectionWorkflow.h"
#include "reconstructionPipeline.h"
#include "plane_geometry.h"
#include "pointcloudviewer.h"

#include <QDebug>
#include <QDialog>
#include <QDir>
#include <QFileInfo>
#include <QPushButton>
#include <QVBoxLayout>
#include <QMessageBox>
#include <algorithm>
#include <cmath>

DetectionPage::DetectionPage(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::DetectionPage)
{
    ui->setupUi(this);

    connect(ui->roiImageLabel, &RoiImageLabel::circleDrawn, this, &DetectionPage::onCircleDrawn);
    connect(ui->roiImageLabel, &RoiImageLabel::circlesErased, this, &DetectionPage::onCirclesErased);
    connect(ui->roiImageLabel, &RoiImageLabel::circleMoved, this, &DetectionPage::onCircleMoved);
    connect(ui->cmbPosition, &QComboBox::currentIndexChanged,
            this, &DetectionPage::onPositionChanged);

    connect(ui->btnBack, &QPushButton::clicked, this, &DetectionPage::backToMain);
    connect(ui->btnClearRoi, &QPushButton::clicked, this, &DetectionPage::onClearRoiClicked);
    connect(ui->btnStartDetection, &QPushButton::clicked, this, &DetectionPage::onStartDetectionClicked);
    connect(ui->btnShowCloud, &QPushButton::clicked, this, &DetectionPage::onShowCloudClicked);

    connect(ui->btnVerticalityRoi, &QPushButton::clicked, this, [this]() {
        selectCircleTarget(CircleTarget::Verticality);
    });
    connect(ui->btnHeightDiffRoi, &QPushButton::clicked, this, [this]() {
        selectCircleTarget(CircleTarget::HeightDiff);
    });

    clearResult();
}

DetectionPage::~DetectionPage()
{
    delete ui;
}

void DetectionPage::setContext(const QString &calibrationRoot,
                               const QString &reconstructionFolder,
                               const BoardConfig &boardConfig)
{
    if (m_reconstructionFolder != reconstructionFolder) {
        m_cachedPointCloudMap.release();
        m_cachedWhiteImage = QImage();
        m_hasCachedPointCloudMap = false;
    }
    m_calibrationRoot = calibrationRoot;
    m_reconstructionFolder = reconstructionFolder;
    m_boardConfig = boardConfig;
    m_activeCircleTarget = CircleTarget::None;
    m_roiConfig = DetectionRoiConfig();
    clearResult();
    if (m_multiPositionMode) {
        loadPositionRoiConfigs();
        m_currentPositionIdx = -1;
        switchToPosition(0, false);
        return;
    }
    if (loadWhiteImage()) {
        loadSavedDetectionRois();
    }
}

void DetectionPage::setDetectionSettings(const DetectionSettings &settings)
{
    m_detectionSettings = settings;
}

void DetectionPage::setPointCloudMap(const cv::Mat &pointCloudMap, const QImage &whiteImage)
{
    if (m_multiPositionMode) {
        m_multiPositionMode = false;
        m_positions.clear();
        m_positionRoiConfigs.clear();
        m_positionVertResults.clear();
        m_positionHeightResults.clear();
        m_hasMultiResults = false;
        m_currentPositionIdx = -1;
        ui->cmbPosition->clear();
        ui->cmbPosition->setVisible(false);
    }
    m_cachedPointCloudMap = pointCloudMap.clone();
    m_cachedWhiteImage = whiteImage.copy();
    m_hasCachedPointCloudMap = !m_cachedPointCloudMap.empty() && !m_cachedWhiteImage.isNull();
    qDebug() << "[DetectionPage] setPointCloudMap:"
             << (m_hasCachedPointCloudMap ? "有效" : "无效")
             << "size:" << m_cachedPointCloudMap.cols << "x" << m_cachedPointCloudMap.rows;
}

void DetectionPage::setMultiPositionData(const QList<PositionCloudData> &positions)
{
    m_positions = positions;
    m_multiPositionMode = !positions.isEmpty();
    m_positionVertResults.clear();
    m_positionHeightResults.clear();
    m_hasMultiResults = false;
    m_cachedPointCloudMap.release();
    m_cachedWhiteImage = QImage();
    m_hasCachedPointCloudMap = false;

    ui->cmbPosition->setVisible(m_multiPositionMode);
    if (!m_multiPositionMode) {
        m_positionRoiConfigs.clear();
        m_currentPositionIdx = -1;
        ui->cmbPosition->clear();
        return;
    }

    {
        QSignalBlocker blocker(ui->cmbPosition);
        ui->cmbPosition->clear();
        for (const auto &pos : m_positions)
            ui->cmbPosition->addItem(pos.label);
        ui->cmbPosition->setCurrentIndex(0);
    }

    clearResult();
    loadPositionRoiConfigs();
    m_currentPositionIdx = -1;
    switchToPosition(0, false);
    log(QString::fromUtf8("多位置检测模式：%1 个位置，每个位置独立点选 ROI，统一检测")
        .arg(m_positions.size()));
}

QImage DetectionPage::loadWhiteImageFromCache() const
{
    return m_cachedWhiteImage;
}

void DetectionPage::onClearRoiClicked()
{
    if (!loadWhiteImage()) return;
    ui->roiImageLabel->setBoxEraseActive(true);
    log(QString::fromUtf8("框选清除：在白光图上拖框，只清除圆心在框内的圆"));
}

void DetectionPage::onCirclesErased(const QRectF &imageRect)
{
    auto centerInRect = [&imageRect](const DetectionCircle &dc) {
        return dc.has && imageRect.contains(dc.center);
    };

    const int beforeV = static_cast<int>(m_roiConfig.verticalityCircles.size());
    const int beforeH = static_cast<int>(m_roiConfig.heightDiffCircles.size());
    m_roiConfig.verticalityCircles.erase(
        std::remove_if(m_roiConfig.verticalityCircles.begin(),
                       m_roiConfig.verticalityCircles.end(), centerInRect),
        m_roiConfig.verticalityCircles.end());
    m_roiConfig.heightDiffCircles.erase(
        std::remove_if(m_roiConfig.heightDiffCircles.begin(),
                       m_roiConfig.heightDiffCircles.end(), centerInRect),
        m_roiConfig.heightDiffCircles.end());

    const int removedV = beforeV - static_cast<int>(m_roiConfig.verticalityCircles.size());
    const int removedH = beforeH - static_cast<int>(m_roiConfig.heightDiffCircles.size());
    log(QString::fromUtf8("框选清除完成：垂直度 %1 个，高度差 %2 个").arg(removedV).arg(removedH));

    saveDetectionRois();
    updateRoiOverlays();
    updateRoiInfoLabel();
}

void DetectionPage::onCircleMoved(CircleTarget target, int index, const cv::Point2f &newCenter)
{
    auto updateList = [newCenter](std::vector<DetectionCircle> &list, int idx) {
        if (idx >= 0 && idx < static_cast<int>(list.size())) {
            list[idx].center = QPointF(newCenter.x, newCenter.y);
        }
    };
    if (target == CircleTarget::Verticality)
        updateList(m_roiConfig.verticalityCircles, index);
    else if (target == CircleTarget::HeightDiff)
        updateList(m_roiConfig.heightDiffCircles, index);
    else
        return;

    saveDetectionRois();
    updateRoiOverlays();
}

void DetectionPage::onShowCloudClicked()
{
    if (!m_hasLastCloud || m_lastCloudPoints.empty()) {
        QMessageBox::information(this, QString::fromUtf8("点云显示"),
                                 QString::fromUtf8("请先完成一次检测。"));
        return;
    }

    auto *dlg = new QDialog(this);
    dlg->setAttribute(Qt::WA_DeleteOnClose);
    dlg->setWindowTitle(QString::fromUtf8("检测点云显示"));
    dlg->resize(900, 650);

    auto *layout = new QVBoxLayout(dlg);
    layout->setContentsMargins(8, 8, 8, 8);
    auto *viewer = new PointCloudViewer(dlg);
    layout->addWidget(viewer);
    dlg->show();
    viewer->setPointCloud(m_lastCloudPoints, m_lastCloudColors);
}

void DetectionPage::onStartDetectionClicked()
{
    if (m_detecting) {
        log(QString::fromUtf8("检测正在进行中，请等待完成"), true);
        return;
    }
    m_detecting = true;
    struct DetectGuard { bool& f; ~DetectGuard() { f = false; } } guard{m_detecting};
    ui->roiImageLabel->clearRoiResults();
    ui->roiImageLabel->setShowDetectionRings(false);
    resetResultLabels();
    m_hasLastCloud = false;
    m_lastCloudPoints.clear();
    m_lastCloudColors.clear();
    ui->btnShowCloud->setEnabled(false);
    m_hasMultiResults = false;
    m_positionVertResults.clear();
    m_positionHeightResults.clear();

    if (!m_multiPositionMode && m_reconstructionFolder.isEmpty()) {
        log(QString::fromUtf8("未设置重建采集文件夹"), true);
        return;
    }

    bool doVerticality = ui->chkVerticality->isChecked();
    bool doHeightDiff = ui->chkHeightDiff->isChecked();

    QString detectionName;
    if (doVerticality && doHeightDiff)
        detectionName = QString::fromUtf8("垂直度检测 + 高度差检测");
    else if (doVerticality)
        detectionName = QString::fromUtf8("垂直度检测");
    else
        detectionName = QString::fromUtf8("高度差检测");

    if (!doVerticality && !doHeightDiff) {
        log(QString::fromUtf8("请至少勾选一项检测"), true);
        return;
    }

    CalibrationData calib;
    QString xmlPath = calibrationXmlPath();
    if (!calib.loadFromXml(xmlPath)) {
        log(QString::fromUtf8("无法读取标定文件 %1").arg(xmlPath), true);
        return;
    }

    if (m_multiPositionMode) {
        if (m_currentPositionIdx >= 0 && m_currentPositionIdx < m_positionRoiConfigs.size())
            m_positionRoiConfigs[m_currentPositionIdx] = m_roiConfig;

        int vertCount = 0;
        int heightCount = 0;
        for (const auto &cfg : m_positionRoiConfigs) {
            for (const auto &dc : cfg.verticalityCircles)
                if (dc.has && dc.radius > 0) ++vertCount;
            for (const auto &dc : cfg.heightDiffCircles)
                if (dc.has && dc.radius > 0) ++heightCount;
        }
        if (doVerticality && vertCount == 0) {
            log(QString::fromUtf8("所有位置均未点选垂直度圆"), true);
            return;
        }
        if (doHeightDiff && heightCount == 0) {
            log(QString::fromUtf8("所有位置均未点选高度差圆"), true);
            return;
        }

        log(QString::fromUtf8("正在检测(多位置)..."));
        runMultiPositionDetection(calib, doVerticality, doHeightDiff);
        return;
    }

    if (doVerticality && m_roiConfig.verticalityCircles.empty()) {
        log(QString::fromUtf8("请先点选垂直度圆"), true);
        return;
    }
    if (doHeightDiff && m_roiConfig.heightDiffCircles.empty()) {
        log(QString::fromUtf8("请先点选高度差圆"), true);
        return;
    }

    log(QString::fromUtf8("正在检测..."));

    DetectionWorkflowInput input;
    input.calib = calib;
    input.imageFolder = m_reconstructionFolder;
    input.reconstructionParams.modThreshold = m_boardConfig.modThreshold;
    input.reconstructionParams.densityPercent = 100;
    input.reconstructionParams.filterType = 0;
    input.detectionParams.verticalityThresholdDeg = m_detectionSettings.verticalityThresholdDeg;
    input.detectionParams.heightDiffThresholdMm = m_detectionSettings.heightDiffThresholdMm;
    input.doVerticality = doVerticality;
    input.doHeightDiff = doHeightDiff;
    for (const auto &dc : m_roiConfig.verticalityCircles) {
        if (!dc.has || dc.radius <= 0) continue;
        DetectionCircleResult cr;
        cr.found = true;
        cr.center = cv::Point2f(dc.center.x(), dc.center.y());
        cr.radius = dc.radius;
        input.verticalityCircles.push_back(cr);
    }
    for (const auto &dc : m_roiConfig.heightDiffCircles) {
        if (!dc.has || dc.radius <= 0) continue;
        DetectionCircleResult cr;
        cr.found = true;
        cr.center = cv::Point2f(dc.center.x(), dc.center.y());
        cr.radius = dc.radius;
        input.heightDiffCircles.push_back(cr);
    }
    input.ringParams.innerTop = m_detectionSettings.ringInnerTop;
    input.ringParams.outerTop = m_detectionSettings.ringOuterTop;
    input.ringParams.ringBase = m_detectionSettings.ringBase;
    input.ringParams.expandRadius = m_detectionSettings.expandRadius;
    input.ringParams.heightBaseRadius = m_detectionSettings.heightBaseRadius;

    DetectionWorkflowResult result;
    auto progressCb = [&](int percent, const QString &msg) {
        Q_UNUSED(percent);
        Q_UNUSED(msg);
        QCoreApplication::processEvents();
    };

    if (m_hasCachedPointCloudMap) {
        qDebug() << "[DetectionPage] 使用缓存的 pointCloudMap，跳过重建";
        result = DetectionWorkflow::executeFromMap(
            m_cachedPointCloudMap, m_cachedWhiteImage, input, progressCb);
    } else {
        result = DetectionWorkflow::execute(input, progressCb);
    }

    if (!result.ok) {
        log(QString::fromUtf8("检测失败：%1").arg(result.error), true);
        return;
    }

    if (doVerticality) {
        ui->roiImageLabel->setRingOffsets(m_detectionSettings.ringInnerTop,
                                          m_detectionSettings.ringOuterTop,
                                          m_detectionSettings.ringBase);
        ui->roiImageLabel->setShowDetectionRings(true);

        std::vector<RoiResult> vertResults;
        for (const auto &sub : result.verticalityResults) {
            vertResults.push_back(sub.boltResult.verticalityPass ? RoiResult::OK : RoiResult::NG);
        }
        ui->roiImageLabel->setVerticalityResults(vertResults);
    }

    if (doHeightDiff) {
        ui->roiImageLabel->setHeightRingOffsets(m_detectionSettings.expandRadius,
                                                 m_detectionSettings.heightBaseRadius);
        ui->roiImageLabel->setShowDetectionRings(true);
        std::vector<RoiResult> heightResults;
        for (const auto &sub : result.heightDiffResults) {
            heightResults.push_back(sub.boltResult.heightDiffPass ? RoiResult::OK : RoiResult::NG);
        }
        ui->roiImageLabel->setHeightDiffResults(heightResults);
    }

    int vertTotal = static_cast<int>(result.verticalityResults.size());
    int vertPass = 0;
    for (const auto &sub : result.verticalityResults)
        if (sub.boltResult.verticalityPass) ++vertPass;
    int heightTotal = static_cast<int>(result.heightDiffResults.size());
    int heightPass = 0;
    for (const auto &sub : result.heightDiffResults)
        if (sub.boltResult.heightDiffPass) ++heightPass;

    QString resultText;
    if (doVerticality && doHeightDiff) {
        resultText = QString::fromUtf8("垂直度：%1/%2 合格\n高度差：%3/%4 合格")
            .arg(vertPass).arg(vertTotal).arg(heightPass).arg(heightTotal);
    } else if (doVerticality) {
        resultText = QString::fromUtf8("垂直度：%1/%2 合格").arg(vertPass).arg(vertTotal);
    } else {
        resultText = QString::fromUtf8("高度差：%1/%2 合格").arg(heightPass).arg(heightTotal);
    }

    auto aggLabel = [](int pass, int total) {
        if (total == 0) return RoiResult::None;
        return (pass == total) ? RoiResult::OK : RoiResult::NG;
    };
    if (doVerticality) {
        updateResultLabel(ui->labelVerticalityResult, QString::fromUtf8("垂直度"), aggLabel(vertPass, vertTotal));
        if (vertTotal > 0)
            ui->labelVerticalityResult->setText(QString::fromUtf8("垂直度：%1/%2 合格").arg(vertPass).arg(vertTotal));
    }
    if (doHeightDiff) {
        updateResultLabel(ui->labelHeightDiffResult, QString::fromUtf8("高度差"), aggLabel(heightPass, heightTotal));
        if (heightTotal > 0)
            ui->labelHeightDiffResult->setText(QString::fromUtf8("高度差：%1/%2 合格").arg(heightPass).arg(heightTotal));
    }

    showResult(result.verticalityResults, result.heightDiffResults);

    {
        int totalTop = 0, totalBase = 0;
        for (const auto &sub : result.verticalityResults) {
            totalTop += static_cast<int>(sub.boltResult.topInlierPoints.size());
            totalBase += static_cast<int>(sub.boltResult.baseInlierPoints.size());
        }
        log(QString::fromUtf8("[DEBUG-DIAG] 点云查看器将接收 %1 个点 (顶面%2 + 底面%3)")
            .arg(result.allDisplayPoints.size()).arg(totalTop).arg(totalBase));
    }

    cachePointCloud(result.allDisplayPoints, result.allDisplayColors);

    QMessageBox::information(this, QString::fromUtf8("检测完成"),
        QString::fromUtf8("%1 已完成：\n%2").arg(detectionName, resultText));
}

void DetectionPage::onCircleDrawn(CircleTarget target, const cv::Point2f &center, float radius)
{
    DetectionCircle dc;
    dc.has = true;
    dc.center = QPointF(center.x, center.y);
    dc.radius = radius;

    if (target == CircleTarget::Verticality) {
        m_roiConfig.verticalityCircles.push_back(dc);
    } else if (target == CircleTarget::HeightDiff) {
        m_roiConfig.heightDiffCircles.push_back(dc);
    }

    saveDetectionRois();
    updateRoiOverlays();
    updateRoiInfoLabel();
}

QString DetectionPage::detectionRoiXmlPath() const
{
    return DetectionRoiConfig::calibPath(m_calibrationRoot);
}

QString DetectionPage::positionRoiXmlPath(int idx) const
{
    if (m_calibrationRoot.isEmpty()) return {};
    const QString sub = QDir(m_calibrationRoot + "/01").exists()
        ? QString() : QStringLiteral("/calib");
    return m_calibrationRoot + sub
        + QString("/detection_roi_pos%1.xml").arg(idx + 1);
}

void DetectionPage::loadPositionRoiConfigs()
{
    m_positionRoiConfigs.clear();
    m_positionRoiConfigs.resize(m_positions.size());
    for (int i = 0; i < m_positions.size(); ++i) {
        DetectionRoiConfig cfg;
        QString error;
        if (!DetectionRoiConfig::load(positionRoiXmlPath(i), &cfg, &error))
            log(QString::fromUtf8("读取位置%1圆配置失败：%2").arg(i + 1).arg(error), true);
        m_positionRoiConfigs[i] = cfg;
    }
}

void DetectionPage::loadSavedDetectionRois()
{
    QString error;
    DetectionRoiConfig loaded;
    if (!DetectionRoiConfig::load(detectionRoiXmlPath(), &loaded, &error)) {
        log(QString::fromUtf8("读取圆配置失败：%1").arg(error), true);
        return;
    }

    m_roiConfig = loaded;

    updateRoiOverlays();
    updateRoiInfoLabel();
}

void DetectionPage::saveDetectionRois()
{
    QString path = m_multiPositionMode
        ? positionRoiXmlPath(qMax(m_currentPositionIdx, 0))
        : detectionRoiXmlPath();
    QString error;
    if (!DetectionRoiConfig::save(path, m_roiConfig, &error)) {
        log(QString::fromUtf8("保存圆配置失败：%1").arg(error), true);
    }
}

void DetectionPage::updateRoiOverlays()
{
    std::vector<CircleSpec> vSpecs;
    std::vector<CircleSpec> hSpecs;

    for (const auto &dc : m_roiConfig.verticalityCircles) {
        if (dc.has && dc.radius > 0) {
            CircleSpec s;
            s.center = cv::Point2f(dc.center.x(), dc.center.y());
            s.radius = dc.radius;
            vSpecs.push_back(s);
        }
    }
    for (const auto &dc : m_roiConfig.heightDiffCircles) {
        if (dc.has && dc.radius > 0) {
            CircleSpec s;
            s.center = cv::Point2f(dc.center.x(), dc.center.y());
            s.radius = dc.radius;
            hSpecs.push_back(s);
        }
    }

    ui->roiImageLabel->setOverlayCircles(vSpecs, hSpecs);
}

void DetectionPage::updateRoiInfoLabel()
{
    qDebug() << "[DetectionPage] 垂直度圆数量:" << m_roiConfig.verticalityCircles.size()
             << "高度差圆数量:" << m_roiConfig.heightDiffCircles.size();
}

void DetectionPage::selectCircleTarget(CircleTarget target)
{
    if (!loadWhiteImage()) return;
    m_activeCircleTarget = target;
    ui->roiImageLabel->setCircleInputTarget(target);

    if (target == CircleTarget::Verticality) {
        m_roiConfig.verticalityCircles.clear();
    } else if (target == CircleTarget::HeightDiff) {
        m_roiConfig.heightDiffCircles.clear();
    }
    saveDetectionRois();
    updateRoiOverlays();
    log(target == CircleTarget::Verticality
        ? QString::fromUtf8("请在白光图上点圆心并拖到边缘定半径（垂直度圆，可连续点选多个）")
        : QString::fromUtf8("请在白光图上点圆心并拖到边缘定半径（高度差圆，可连续点选多个）"));
}

void DetectionPage::onPositionChanged(int index)
{
    switchToPosition(index, false);
}

void DetectionPage::switchToPosition(int idx, bool forceReloadRois)
{
    if (idx < 0 || idx >= m_positions.size()) return;
    if (forceReloadRois)
        loadPositionRoiConfigs();
    if (m_currentPositionIdx >= 0 && m_currentPositionIdx < m_positionRoiConfigs.size())
        m_positionRoiConfigs[m_currentPositionIdx] = m_roiConfig;
    m_currentPositionIdx = idx;
    m_roiConfig = m_positionRoiConfigs.value(idx);
    ui->roiImageLabel->setImage(m_positions[idx].whiteImage);
    updateRoiOverlays();
    applyPositionResultsToLabel(idx);
}

void DetectionPage::applyPositionResultsToLabel(int idx)
{
    if (!m_multiPositionMode || !m_hasMultiResults) return;
    if (idx < 0 || idx >= m_positionVertResults.size()) return;

    ui->roiImageLabel->clearRoiResults();
    ui->roiImageLabel->setShowDetectionRings(false);
    if (ui->chkVerticality->isChecked() && !m_positionVertResults[idx].empty()) {
        ui->roiImageLabel->setRingOffsets(m_detectionSettings.ringInnerTop,
                                          m_detectionSettings.ringOuterTop,
                                          m_detectionSettings.ringBase);
        std::vector<RoiResult> vertResults;
        for (const auto &sub : m_positionVertResults[idx])
            vertResults.push_back(sub.boltResult.verticalityPass ? RoiResult::OK : RoiResult::NG);
        ui->roiImageLabel->setVerticalityResults(vertResults);
        ui->roiImageLabel->setShowDetectionRings(true);
    }
    if (ui->chkHeightDiff->isChecked() && !m_positionHeightResults[idx].empty()) {
        ui->roiImageLabel->setHeightRingOffsets(m_detectionSettings.expandRadius,
                                                 m_detectionSettings.heightBaseRadius);
        std::vector<RoiResult> heightResults;
        for (const auto &sub : m_positionHeightResults[idx])
            heightResults.push_back(sub.boltResult.heightDiffPass ? RoiResult::OK : RoiResult::NG);
        ui->roiImageLabel->setHeightDiffResults(heightResults);
        ui->roiImageLabel->setShowDetectionRings(true);
    }
}

void DetectionPage::runMultiPositionDetection(const CalibrationData &calib,
                                               bool doVerticality, bool doHeightDiff)
{
    std::vector<DetectionSubResult> vertAll;
    std::vector<DetectionSubResult> heightAll;
    std::vector<cv::Point3f> mergedPoints;
    std::vector<cv::Vec3f> mergedColors;
    m_positionVertResults = QVector<std::vector<DetectionSubResult>>(m_positions.size());
    m_positionHeightResults = QVector<std::vector<DetectionSubResult>>(m_positions.size());

    auto progressCb = [&](int percent, const QString &msg) {
        Q_UNUSED(percent);
        Q_UNUSED(msg);
        QCoreApplication::processEvents();
    };

    auto translateSubs = [](std::vector<DetectionSubResult> &subs, const cv::Point3f &offset) {
        for (auto &sub : subs) {
            for (auto &p : sub.topInlierPoints) p += offset;
            for (auto &p : sub.baseInlierPoints) p += offset;
            for (auto &p : sub.boltResult.topInlierPoints) p += offset;
            for (auto &p : sub.boltResult.baseInlierPoints) p += offset;
        }
    };

    for (int i = 0; i < m_positions.size(); ++i) {
        const PositionCloudData &posData = m_positions[i];
        const DetectionRoiConfig &cfg = m_positionRoiConfigs.value(i);

        DetectionWorkflowInput input;
        input.calib = calib;
        input.imageFolder = m_reconstructionFolder;
        input.reconstructionParams.modThreshold = m_boardConfig.modThreshold;
        input.reconstructionParams.densityPercent = 100;
        input.reconstructionParams.filterType = 0;
        input.detectionParams.verticalityThresholdDeg = m_detectionSettings.verticalityThresholdDeg;
        input.detectionParams.heightDiffThresholdMm = m_detectionSettings.heightDiffThresholdMm;
        input.doVerticality = doVerticality;
        input.doHeightDiff = doHeightDiff;
        for (const auto &dc : cfg.verticalityCircles) {
            if (!dc.has || dc.radius <= 0) continue;
            DetectionCircleResult cr;
            cr.found = true;
            cr.center = cv::Point2f(dc.center.x(), dc.center.y());
            cr.radius = dc.radius;
            input.verticalityCircles.push_back(cr);
        }
        for (const auto &dc : cfg.heightDiffCircles) {
            if (!dc.has || dc.radius <= 0) continue;
            DetectionCircleResult cr;
            cr.found = true;
            cr.center = cv::Point2f(dc.center.x(), dc.center.y());
            cr.radius = dc.radius;
            input.heightDiffCircles.push_back(cr);
        }
        input.ringParams.innerTop = m_detectionSettings.ringInnerTop;
        input.ringParams.outerTop = m_detectionSettings.ringOuterTop;
        input.ringParams.ringBase = m_detectionSettings.ringBase;
        input.ringParams.expandRadius = m_detectionSettings.expandRadius;
        input.ringParams.heightBaseRadius = m_detectionSettings.heightBaseRadius;

        if (input.verticalityCircles.empty()) input.doVerticality = false;
        if (input.heightDiffCircles.empty()) input.doHeightDiff = false;
        if (!input.doVerticality && !input.doHeightDiff) {
            log(QString::fromUtf8("位置%1：无圆配置，跳过").arg(i + 1));
            continue;
        }

        log(QString::fromUtf8("位置%1 (%2mm) 检测中...")
            .arg(i + 1).arg(posData.posMm, 0, 'f', 2));

        DetectionWorkflowResult result = DetectionWorkflow::executeFromMap(
            posData.pointCloudMap, posData.whiteImage, input, progressCb);
        if (!result.ok) {
            log(QString::fromUtf8("位置%1 检测失败：%2").arg(i + 1).arg(result.error), true);
            return;
        }

        translateSubs(result.verticalityResults, posData.offset);
        translateSubs(result.heightDiffResults, posData.offset);
        for (auto &p : result.allDisplayPoints) p += posData.offset;

        m_positionVertResults[i] = result.verticalityResults;
        m_positionHeightResults[i] = result.heightDiffResults;
        vertAll.insert(vertAll.end(), result.verticalityResults.begin(), result.verticalityResults.end());
        heightAll.insert(heightAll.end(), result.heightDiffResults.begin(), result.heightDiffResults.end());
        mergedPoints.insert(mergedPoints.end(), result.allDisplayPoints.begin(), result.allDisplayPoints.end());
        mergedColors.insert(mergedColors.end(), result.allDisplayColors.begin(), result.allDisplayColors.end());
        showPositionResult(posData.label, result.verticalityResults, result.heightDiffResults);
    }

    m_hasMultiResults = true;

    int vertTotal = static_cast<int>(vertAll.size());
    int vertPass = 0;
    for (const auto &sub : vertAll)
        if (sub.boltResult.verticalityPass) ++vertPass;
    int heightTotal = static_cast<int>(heightAll.size());
    int heightPass = 0;
    for (const auto &sub : heightAll)
        if (sub.boltResult.heightDiffPass) ++heightPass;

    QString resultText;
    if (doVerticality && doHeightDiff) {
        resultText = QString::fromUtf8("垂直度：%1/%2 合格\n高度差：%3/%4 合格")
            .arg(vertPass).arg(vertTotal).arg(heightPass).arg(heightTotal);
    } else if (doVerticality) {
        resultText = QString::fromUtf8("垂直度：%1/%2 合格").arg(vertPass).arg(vertTotal);
    } else {
        resultText = QString::fromUtf8("高度差：%1/%2 合格").arg(heightPass).arg(heightTotal);
    }

    auto aggLabel = [](int pass, int total) {
        if (total == 0) return RoiResult::None;
        return (pass == total) ? RoiResult::OK : RoiResult::NG;
    };
    if (doVerticality) {
        updateResultLabel(ui->labelVerticalityResult, QString::fromUtf8("垂直度"), aggLabel(vertPass, vertTotal));
        if (vertTotal > 0)
            ui->labelVerticalityResult->setText(QString::fromUtf8("垂直度：%1/%2 合格").arg(vertPass).arg(vertTotal));
    }
    if (doHeightDiff) {
        updateResultLabel(ui->labelHeightDiffResult, QString::fromUtf8("高度差"), aggLabel(heightPass, heightTotal));
        if (heightTotal > 0)
            ui->labelHeightDiffResult->setText(QString::fromUtf8("高度差：%1/%2 合格").arg(heightPass).arg(heightTotal));
    }

    applyPositionResultsToLabel(m_currentPositionIdx);

    log(QString::fromUtf8("[DEBUG-DIAG] 多位置合并点云将接收 %1 个点").arg(mergedPoints.size()));
    cachePointCloud(mergedPoints, mergedColors);

    QString detectionName;
    if (doVerticality && doHeightDiff)
        detectionName = QString::fromUtf8("多位置垂直度检测 + 高度差检测");
    else if (doVerticality)
        detectionName = QString::fromUtf8("多位置垂直度检测");
    else
        detectionName = QString::fromUtf8("多位置高度差检测");

    QMessageBox::information(this, QString::fromUtf8("检测完成"),
        QString::fromUtf8("%1 已完成（%2 个位置）：\n%3")
            .arg(detectionName).arg(m_positions.size()).arg(resultText));
}

QString DetectionPage::calibrationXmlPath() const
{
    QString direct = m_calibrationRoot + "/system_calib.xml";
    if (QFileInfo::exists(direct)) return direct;
    return m_calibrationRoot + "/calib/system_calib.xml";
}

QString DetectionPage::whiteImagePath() const
{
    return QString("%1/%2.bmp").arg(m_reconstructionFolder).arg(m_boardConfig.imageIndex, 2, 10, QChar('0'));
}

bool DetectionPage::loadWhiteImage()
{
    if (m_multiPositionMode) {
        if (m_currentPositionIdx < 0 || m_currentPositionIdx >= m_positions.size())
            return false;
        ui->roiImageLabel->setImage(m_positions[m_currentPositionIdx].whiteImage);
        return true;
    }

    if (m_reconstructionFolder.isEmpty()) {
        log(QString::fromUtf8("状态：未设置重建采集文件夹，请先完成或选择重建采集"), true);
        return false;
    }

    QString path = whiteImagePath();
    QImage image(path);
    if (image.isNull()) {
        log(QString::fromUtf8("状态：无法读取白光图 %1").arg(path), true);
        return false;
    }

    ui->roiImageLabel->setImage(image);
    return true;
}

void DetectionPage::log(const QString &text, bool error)
{
    QString prefix = error ? "[ERROR] " : "[INFO]  ";
    ui->textBrowser_log->append(QString("%1%2").arg(prefix, text));
    qDebug() << "[DetectionPage]" << text;
}

void DetectionPage::showResult(const std::vector<DetectionSubResult> &vertResults,
                               const std::vector<DetectionSubResult> &heightResults)
{
    showPositionResult(QString(), vertResults, heightResults);
}

void DetectionPage::showPositionResult(const QString &positionLabel,
                                       const std::vector<DetectionSubResult> &vertResults,
                                       const std::vector<DetectionSubResult> &heightResults)
{
    const QString prefix = positionLabel.isEmpty()
        ? QString() : positionLabel + QStringLiteral(" ");
    for (size_t i = 0; i < vertResults.size(); ++i) {
        const auto &r = vertResults[i].boltResult;
        if (!r.ok) {
            ui->textBrowser_log->append(QString("[FAIL ] %1垂直度圆 %2：%3").arg(prefix).arg(i + 1).arg(r.message));
            continue;
        }
        ui->textBrowser_log->append(QString("[RESULT] %1垂直度圆 %2：%3° / %4° [%5]")
            .arg(prefix)
            .arg(i + 1)
            .arg(r.verticalityDeg, 0, 'f', 3)
            .arg(m_detectionSettings.verticalityThresholdDeg, 0, 'f', 3)
            .arg(r.verticalityPass ? QString::fromUtf8("合格") : QString::fromUtf8("不合格")));
    }

    for (size_t i = 0; i < heightResults.size(); ++i) {
        const auto &r = heightResults[i].boltResult;
        if (!r.ok) {
            ui->textBrowser_log->append(QString("[FAIL ] %1高度差圆 %2：%3").arg(prefix).arg(i + 1).arg(r.message));
            continue;
        }
        ui->textBrowser_log->append(QString("[RESULT] %1高度差圆 %2：%3 mm / %4 mm [%5]")
            .arg(prefix)
            .arg(i + 1)
            .arg(r.heightDiffMm, 0, 'f', 3)
            .arg(m_detectionSettings.heightDiffThresholdMm, 0, 'f', 3)
            .arg(r.heightDiffPass ? QString::fromUtf8("合格") : QString::fromUtf8("不合格")));
    }
}

void DetectionPage::cachePointCloud(const std::vector<cv::Point3f> &points,
                                    const std::vector<cv::Vec3f> &colors)
{
    m_lastCloudPoints = points;
    m_lastCloudColors = colors;
    m_hasLastCloud = !m_lastCloudPoints.empty();
    ui->btnShowCloud->setEnabled(m_hasLastCloud);
}

void DetectionPage::updateResultLabel(QLabel *label, const QString &name, RoiResult result)
{
    QString state;
    QString style;
    if (result == RoiResult::OK) {
        state = QString::fromUtf8("合格");
        style = "QLabel { background: #dff7e7; color: #087a2f; border: 2px solid #14a84a; "
                "border-radius: 8px; padding: 10px; font-size: 18px; font-weight: bold; }";
    } else if (result == RoiResult::NG) {
        state = QString::fromUtf8("不合格");
        style = "QLabel { background: #ffe2e2; color: #b00020; border: 2px solid #d93636; "
                "border-radius: 8px; padding: 10px; font-size: 18px; font-weight: bold; }";
    } else {
        state = QString::fromUtf8("未检测");
        style = "QLabel { background: #eeeeee; color: #666666; border: 1px solid #bbbbbb; "
                "border-radius: 8px; padding: 10px; font-size: 18px; font-weight: bold; }";
    }

    label->setText(QString::fromUtf8("%1：%2").arg(name, state));
    label->setStyleSheet(style);
}

void DetectionPage::resetResultLabels()
{
    updateResultLabel(ui->labelVerticalityResult, QString::fromUtf8("垂直度"), RoiResult::None);
    updateResultLabel(ui->labelHeightDiffResult, QString::fromUtf8("高度差"), RoiResult::None);
}

void DetectionPage::clearResult()
{
    ui->textBrowser_log->clear();
    m_hasLastCloud = false;
    m_lastCloudPoints.clear();
    m_lastCloudColors.clear();
    ui->btnShowCloud->setEnabled(false);
    resetResultLabels();
    log(QString::fromUtf8("请点选圆后开始检测"));
}
