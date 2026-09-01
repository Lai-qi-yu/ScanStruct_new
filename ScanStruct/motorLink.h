#ifndef MOTORLINK_H
#define MOTORLINK_H

#include <QObject>
#include <QSerialPort>
#include <QString>
#include <QStringList>
#include <QTimer>

// STM32 步进电机导轨的串口状态（对应 `status` 应答）
struct MotorStatus {
    bool running = false;   // 连续运行中
    bool busy = false;      // 定位运动中
    QString dir;            // "cw" / "ccw"
    int speedHz = 0;
    double posMm = 0.0;
    bool valid = false;     // 是否收到过有效 status
};

// 可单测的纯协议解析（与串口无关）
namespace MotorProtocol {

// 从累积缓冲中切出完整行（\r、\n、\r\n 均为行界，空行丢弃），余量留在缓冲
QStringList takeLines(QByteArray *buffer);

enum class ResponseKind { Ok, Error, Status, Unknown };
ResponseKind classifyResponse(const QString &line);

// "running=0 busy=0 dir=cw speed=400 pos=0.00mm" → MotorStatus
bool parseStatusLine(const QString &line, MotorStatus *out);

// 回显行判断：与已发送命令文本一致（忽略大小写与首尾空白）
bool isEchoLine(const QString &line, const QString &sentCommand);

} // namespace MotorProtocol

// 步进电机串口封装（STM32 + 水平导轨，协议见 E:\STM32_Proj\00_stepper_horizontal_slide_control\docs\串口协议.md）
// 全异步：命令经内部队列串行下发，应答/状态以信号抛出；不做任何阻塞等待
class MotorLink : public QObject
{
    Q_OBJECT
public:
    explicit MotorLink(QObject *parent = nullptr);
    ~MotorLink();

    bool openMotor(const QString &portName);   // 115200 8N1
    void closeMotor();
    bool isOpen() const { return m_port && m_port->isOpen(); }

    // === 命令（异步，结果见 commandFinished / motionFinished） ===
    void setSpeed(int hz);          // 1~10000 Hz
    void moveRelative(double mm);
    void moveAbsolute(double mm);
    void goHome();
    void setOrigin();
    void stopMotor();               // 停止连续转动与定位运动

    MotorStatus lastStatus() const { return m_lastStatus; }
    void requestStatus();           // 主动查询一次

    // === 运动监控 ===
    bool isMotionActive() const { return m_motionTimer->isActive(); }
    void cancelMotionMonitor();     // 停止轮询且不发 motionFinished（用户主动停止场景）
    void setMotionTimeoutMs(int ms) { m_motionTimeoutMs = ms; }
    static constexpr double positionToleranceMm = 0.05;

signals:
    void connectionChanged(bool connected);
    void commandFinished(const QString &cmd, bool ok, const QString &detail);
    void statusUpdated(const MotorStatus &status);
    void motionFinished(bool ok, double finalPosMm, const QString &error);
    void logMessage(const QString &msg);

private:
    struct PendingCommand {
        QString text;               // 不含终止符
        bool expectsStatus = false; // status 命令的应答是 running=... 行
        bool isMotion = false;      // move/moveabs/home：OK 后启动运动监控
        bool hasExpectedPos = false;
        double expectedPosMm = 0.0;
    };

    void enqueueCommand(const PendingCommand &cmd);
    void sendNextCommand();
    void finishCurrentCommand(bool ok, const QString &detail);
    void startMotionMonitor(bool hasExpectedPos, double expectedPosMm);
    void stopMotionMonitor();
    void evaluateMotionStatus(const MotorStatus &status);

    QSerialPort *m_port = nullptr;
    QByteArray m_rxBuffer;
    PendingCommand m_current;
    bool m_hasCurrent = false;
    QList<PendingCommand> m_queue;
    QTimer *m_responseTimer = nullptr;  // 单条命令应答超时
    QTimer *m_motionTimer = nullptr;    // 运动监控轮询
    QTimer *m_motionDeadline = nullptr; // 运动总超时
    MotorStatus m_lastStatus;
    bool m_monitoring = false;
    bool m_monitorHasExpected = false;
    double m_monitorExpectedPosMm = 0.0;
    int m_motionTimeoutMs = 120000;
};

#endif // MOTORLINK_H
