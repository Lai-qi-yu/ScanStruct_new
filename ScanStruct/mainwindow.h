#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#define NOMINMAX
#include <QMainWindow>
#include <QTimer>
#include <QComboBox>
#include <QPointer>
#include "camera_cal.h"
#include "imagepreviewwindow.h"
#include "pointcloudviewer.h"
#include "cameraLink.h"
#include "boardConfig.h"
#include "projLink.h"
#include "motorLink.h"
#include "railScanController.h"
#include "syncWorker.h"
#include "plane_geometry.h"
#include "phase_unwrap.h"
#include "reconstructionPipeline.h"
#include "burnDialog.h"
#include "projectorSettingsDialog.h"
#include "calibboardheatmap.h"
#include "calibboardpointcloudviewer.h"
#include "detectionPage.h"
#include "detectionRoiConfig.h"

QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class MotorDialog;
class RailScanDialog;

extern QString g_imageFolder;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    void onRecalibrateRequested(const QStringList &includeSubDirs);

private:
    void runCameraCalibration(const QStringList &includeSubDirs = QStringList());

private slots:
    QString onImportImageFolder();
    void on_btn_pra_clicked();
    void on_btn_cam_cal_clicked();
    void onShowCameraPreviewAfterChart();
    void onPreviewImages(const QStringList &names, const QStringList &paths, const QList<QPixmap> &images);
    void on_btn_cam_clicked();
    void on_btn_proj_clicked();
    void on_btn_motor_clicked();
    void on_btn_proj_burn_clicked();
    void on_btn_proj_settings_clicked();
    void onProjectorSettingsClosed();
    void on_btn_collect_clicked();
    void on_btn_reconstruct_collect_clicked();
    void on_btn_rail_scan_clicked();
    void on_btn_stop_collect_clicked();
    void on_btn_clear_clicked();
    void on_btn_pro_cal_clicked();
    void on_btn_calib_board_clicked();
    void on_btn_restruct_clicked();
    void on_btn_rail_restruct_clicked();
    void on_btn_display_clicked();
    void on_btn_detection_clicked();
    void updateCameraDisplay(const QImage& image);
    void handleCameraError(const QString& error);
    void onCaptureTimeout();
    void onSyncFinished(const CaptureResult &result);

private:
    // ---- 相机画面放大 ----
    bool eventFilter(QObject *watched, QEvent *event) override;
    void toggleCameraEnlarge();
    bool m_camEnlarged = false;      // 相机画面是否处于全屏放大状态
    QImage m_lastCamImage;           // 最近一帧相机画面（放大/还原切换时重绘）

    // ---- 图像预览 ----
    QPointer<imagepreviewwindow> imageW;
    QStringList m_pendingPreviewNames;
    QStringList m_pendingPreviewPaths;
    QList<QPixmap> m_pendingPreviewImages;
    bool m_pendingCameraPreview = false;
    bool m_cameraChartShown = false;

    // ---- 文件/目录 ----
    QString selectedFolderPath;
    QString m_selectedFolder;               // 当前工作根目录（含 calib/、reconstruct/ 子目录）
    QString m_calibrationRoot;              // 标定根目录（进入工作流时的快照，辅助框 loadAssistRoiCache 使用）
    QString m_reconstructionFolder;         // 重建数据目录（含 00~24.bmp）
    QString m_currentDataDir;               // 当前采集批次保存路径
    const QStringList m_supportedImageFormats = {
        "*.png", "*.jpg", "*.jpeg", "*.bmp", "*.gif", "*.tiff"
    };

    // ---- 标定配置 ----
    BoardConfig m_boardConfig;

    // ---- 点云数据与显示 ----
    PointCloudViewer *m_pcViewer;           // 点云查看器控件
    DetectionPage *m_detectionPage = nullptr;
    std::vector<cv::Point3f> m_currentPointCloud;  // 采样后的点云 (用于检测)
    cv::Mat m_pointCloudMap;                // 稠密点云图 (CV_32FC3, 每个像素一个3D点)
    int m_pointCloudMapWidth = 0;
    int m_pointCloudMapHeight = 0;
    QList<PositionCloudData> m_railPositionData;   // 多位置重建的各位置数据（拼接检测用）

    // ---- 重建中间结果 (相位/调制/标定矩阵) ----
    cv::Mat m_phaV, m_phaH;                 // 垂直/水平绝对相位图
    cv::Mat m_projX, m_projY;               // 投影仪像素对应坐标
    cv::Mat m_Hc, m_Hp;                     // 相机/投影仪投影矩阵 (3x4)
    cv::Mat m_Kc, m_distCoeffs;             // 相机内参和畸变系数
    cv::Mat m_modulation;                   // 调制强度图
    int m_prjWidth = 1280;                // 投影仪分辨率 (DLP3010)
    int m_prjHeight = 720;

    // ---- UI ----
    Ui::MainWindow *ui;

    // ---- 硬件设备 ----
    camera_link* m_camera;
    ProjectorLink* m_projector;
    ProjectorSettingsDialog* m_projSettingsDlg = nullptr;
    MotorLink* m_motor;
    MotorDialog* m_motorDlg = nullptr;
    RailScanController* m_railScan = nullptr;
    RailScanDialog* m_railScanDlg = nullptr;

    // ---- 采集状态 ----
    int m_collectionCounter;
    bool m_cameraConnected;                 // 相机是否已连接并预览中
    bool m_projectorProjecting;             // 投影仪是否正在投影采集中
    QTimer* m_captureTimer;                 // 步进采集定时器
    int m_currentFlashImage;                // 当前投影的图片索引
    int m_totalFlashImages;                 // Flash中图片总数
    int m_batchIndex = 1;                   // 标定采集批次号 (01, 02, ...)
    int m_reconstructBatchIndex = 1;        // 重建采集批次号
    bool m_isReconstructCollection = false; // 当前采集是否是重建采集模式

    // ---- 同步采集工作线程 ----
    SyncWorker *m_syncWorker;

    // ---- 采集控制器 ----
    class CaptureController *m_captureController;

    void showCalibBoardDistances();

    static bool triangulatePoint(double uc, double vc, double up, double vp,
                                  const double Hc[12], const double Hp[12],
                                  double &X, double &Y, double &Z);

    void showCalibBoardCircleCloud();
    bool loadFirstCalibBoardFolder(QString &boardFolder);
    bool reconstructDenseCloud(const QString &boardFolder,
                               cv::Mat &pointCloudMap,
                               int &mapWidth, int &mapHeight);
    bool extractCircleClouds(const cv::Mat &pointCloudMap,
                              BoardCircleCloudData &data);

    void updateCollectButtonsState(bool collecting);
    QString calibFolder() const;
    DetectionPage::DetectionSettings currentDetectionSettings() const;
    void loadDetectionSettings();
    void saveDetectionSettings();
    void openBoardSettingsDialog();
    void loadAssistRoiCache();

    // ---- 辅助框缓存 ----
    DetectionRoiConfig m_assistRoiCache;
    bool m_assistRoiCached = false;

    void syncProjectorLedUiFromConfig();
    void syncProjectorLedConfigFromUi();
    bool refreshProjectorLedUiFromDevice();
    void applyProjectorLedCurrents();
};

#endif
