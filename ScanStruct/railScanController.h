#ifndef RAILSCANCONTROLLER_H
#define RAILSCANCONTROLLER_H

#include <QObject>
#include <QStringList>
#include <QTimer>

#include "syncWorker.h"
#include "motorLink.h"
#include "captureController.h"

// 导轨自动扫描配置
struct RailScanConfig {
    double startPosMm = 0.0;
    double endPosMm = 100.0;
    double stepMm = 50.0;
    int speedHz = 800;          // 定位运动脉冲频率
    int settleMs = 500;        // 运动到位后机械稳定等待
    bool homeFirst = false;    // 扫描前先回零
    QString rootFolder;        // 保存根目录（批次写入 <root>/reconstruct/NN）
    CaptureSessionConfig captureBase; // 相机/投影仪采集参数（含 flashCount）
};

// 导轨全自动多位置扫描控制器：
// 回零(可选) → 设速 → 逐位置[ moveabs → 稳定 → SyncWorker 采集 → 写 rail_pos.txt ] → 结束
// 全信号驱动，过程中不弹任何模态对话框（SyncWorker 定时器重入老坑），结果只通过 scanFinished 抛出
class RailScanController : public QObject
{
    Q_OBJECT
public:
    explicit RailScanController(QObject *parent = nullptr);

    void bind(MotorLink *motor, SyncWorker *worker, CaptureController *capture);
    bool start(const RailScanConfig &config);
    void abort();          // 用户主动停止
    bool isActive() const { return m_state != State::Idle; }

    void onCaptureFinished(const CaptureResult &result); // 由 MainWindow::onSyncFinished 转交

signals:
    void scanStarted();
    void scanProgress(int posIndex, int posTotal, double posMm, const QString &stateText);
    void scanLog(const QString &msg);
    void scanFinished(bool ok, const QString &summary, int capturedPositions);

private:
    enum class State { Idle, Homing, SettingSpeed, Moving, Settling, Capturing };

    void applySpeed();
    void moveToPosition(int index);
    void beginCapture();
    void advanceToNextPosition();
    void failScan(const QString &reason);
    void finishScan(bool ok, const QString &summary);
    QString nextBatchDir();

    MotorLink *m_motor = nullptr;
    SyncWorker *m_worker = nullptr;
    CaptureController *m_capture = nullptr;

    State m_state = State::Idle;
    RailScanConfig m_cfg;
    QList<double> m_positions;
    int m_posIndex = 0;
    int m_completed = 0;
    QString m_currentBatchDir;
    QString m_speedCmdText;
    QTimer *m_settleTimer = nullptr;
};

#endif // RAILSCANCONTROLLER_H
