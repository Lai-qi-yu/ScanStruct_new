#include "motorLink.h"

#include <QRegularExpression>

namespace MotorProtocol {

QStringList takeLines(QByteArray *buffer)
{
    QStringList lines;
    if (!buffer || buffer->isEmpty())
        return lines;

    int start = 0;
    for (int i = 0; i < buffer->size(); ++i) {
        const char c = buffer->at(i);
        if (c == '\r' || c == '\n') {
            if (i > start)
                lines << QString::fromLatin1(buffer->mid(start, i - start));
            start = i + 1;
        }
    }
    if (start > 0)
        buffer->remove(0, start);
    return lines;
}

ResponseKind classifyResponse(const QString &line)
{
    const QString t = line.trimmed();
    if (t.compare("OK", Qt::CaseInsensitive) == 0 || t.startsWith("OK ", Qt::CaseInsensitive))
        return ResponseKind::Ok;
    if (t.startsWith("ERR ", Qt::CaseInsensitive) || t.compare("ERR", Qt::CaseInsensitive) == 0)
        return ResponseKind::Error;
    if (t.startsWith("running=", Qt::CaseInsensitive))
        return ResponseKind::Status;
    return ResponseKind::Unknown;
}

bool parseStatusLine(const QString &line, MotorStatus *out)
{
    if (!out)
        return false;
    static const QRegularExpression re(
        "^running=([01])\\s+busy=([01])\\s+dir=(\\S+)\\s+speed=(\\d+)\\s+pos=(-?\\d+(?:\\.\\d+)?)mm\\s*$",
        QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch m = re.match(line.trimmed());
    if (!m.hasMatch())
        return false;

    out->running = m.captured(1) == "1";
    out->busy = m.captured(2) == "1";
    out->dir = m.captured(3).toLower();
    out->speedHz = m.captured(4).toInt();
    out->posMm = m.captured(5).toDouble();
    out->valid = true;
    return true;
}

bool isEchoLine(const QString &line, const QString &sentCommand)
{
    return line.trimmed().compare(sentCommand.trimmed(), Qt::CaseInsensitive) == 0;
}

} // namespace MotorProtocol

MotorLink::MotorLink(QObject *parent)
    : QObject(parent)
{
    m_port = new QSerialPort(this);
    connect(m_port, &QSerialPort::readyRead, this, [this]() {
        m_rxBuffer.append(m_port->readAll());
        const QStringList lines = MotorProtocol::takeLines(&m_rxBuffer);
        for (const QString &line : lines) {
            if (m_hasCurrent && MotorProtocol::isEchoLine(line, m_current.text))
                continue; // 设备逐字符回显，跳过自身命令行

            const MotorProtocol::ResponseKind kind = MotorProtocol::classifyResponse(line);
            switch (kind) {
            case MotorProtocol::ResponseKind::Ok: {
                const QString detail = line.trimmed().mid(2).trimmed();
                finishCurrentCommand(true, detail);
                break;
            }
            case MotorProtocol::ResponseKind::Error: {
                const QString detail = line.trimmed().mid(3).trimmed();
                finishCurrentCommand(false, detail);
                break;
            }
            case MotorProtocol::ResponseKind::Status: {
                MotorStatus st;
                if (MotorProtocol::parseStatusLine(line, &st)) {
                    m_lastStatus = st;
                    emit statusUpdated(st);
                    if (m_hasCurrent && m_current.expectsStatus)
                        finishCurrentCommand(true, QString());
                    if (m_monitoring)
                        evaluateMotionStatus(st);
                }
                break;
            }
            case MotorProtocol::ResponseKind::Unknown:
                // 上电 banner 等未知行：忽略
                break;
            }
        }
    });
    connect(m_port, &QSerialPort::errorOccurred, this, [this](QSerialPort::SerialPortError error) {
        if (error == QSerialPort::NoError)
            return;
        if (m_port->isOpen()) {
            emit logMessage(QString("串口错误(%1): %2").arg(static_cast<int>(error))
                                .arg(m_port->errorString()));
            if (m_monitoring)
                stopMotionMonitor();
            closeMotor();
        }
    });

    m_responseTimer = new QTimer(this);
    m_responseTimer->setSingleShot(true);
    m_responseTimer->setInterval(1000);
    connect(m_responseTimer, &QTimer::timeout, this, [this]() {
        if (!m_hasCurrent)
            return;
        const QString cmd = m_current.text;
        emit commandFinished(cmd, false, QStringLiteral("应答超时"));
        emit logMessage(QString("命令[%1]应答超时").arg(cmd));
        m_hasCurrent = false;
        sendNextCommand();
    });

    m_motionTimer = new QTimer(this);
    m_motionTimer->setInterval(200);
    connect(m_motionTimer, &QTimer::timeout, this, [this]() {
        if (!isOpen()) {
            stopMotionMonitor();
            emit motionFinished(false, m_lastStatus.posMm, QStringLiteral("串口已断开"));
            return;
        }
        PendingCommand st;
        st.text = QStringLiteral("status");
        st.expectsStatus = true;
        enqueueCommand(st);
    });

    m_motionDeadline = new QTimer(this);
    m_motionDeadline->setSingleShot(true);
    m_motionDeadline->setInterval(m_motionTimeoutMs);
    connect(m_motionDeadline, &QTimer::timeout, this, [this]() {
        if (!m_monitoring)
            return;
        stopMotionMonitor();
        emit motionFinished(false, m_lastStatus.posMm, QStringLiteral("运动超时"));
    });
}

MotorLink::~MotorLink()
{
    stopMotionMonitor();
}

bool MotorLink::openMotor(const QString &portName)
{
    if (isOpen()) {
        emit logMessage(QStringLiteral("电机串口已处于连接状态"));
        return true;
    }

    m_port->setPortName(portName);
    m_port->setBaudRate(QSerialPort::Baud115200);
    m_port->setDataBits(QSerialPort::Data8);
    m_port->setParity(QSerialPort::NoParity);
    m_port->setStopBits(QSerialPort::OneStop);
    m_port->setFlowControl(QSerialPort::NoFlowControl);

    if (!m_port->open(QIODevice::ReadWrite)) {
        emit logMessage(QString("电机串口打开失败: %1").arg(m_port->errorString()));
        return false;
    }

    m_rxBuffer.clear();
    m_lastStatus = MotorStatus();
    emit logMessage(QString("电机串口已连接: %1 (115200 8N1)").arg(portName));
    emit connectionChanged(true);
    return true;
}

void MotorLink::closeMotor()
{
    if (m_port->isOpen()) {
        m_port->close();
        emit logMessage(QStringLiteral("电机串口已断开"));
    }
    m_hasCurrent = false;
    m_queue.clear();
    m_responseTimer->stop();
    m_rxBuffer.clear();
    emit connectionChanged(false);
}

void MotorLink::setSpeed(int hz)
{
    PendingCommand cmd;
    cmd.text = QString("speed %1").arg(qBound(1, hz, 10000));
    enqueueCommand(cmd);
}

void MotorLink::moveRelative(double mm)
{
    PendingCommand cmd;
    cmd.text = QString("move %1").arg(mm, 0, 'f', 3);
    cmd.isMotion = true;
    if (m_lastStatus.valid) {
        cmd.hasExpectedPos = true;
        cmd.expectedPosMm = m_lastStatus.posMm + mm;
    }
    enqueueCommand(cmd);
}

void MotorLink::moveAbsolute(double mm)
{
    PendingCommand cmd;
    cmd.text = QString("moveabs %1").arg(mm, 0, 'f', 3);
    cmd.isMotion = true;
    cmd.hasExpectedPos = true;
    cmd.expectedPosMm = mm;
    enqueueCommand(cmd);
}

void MotorLink::goHome()
{
    PendingCommand cmd;
    cmd.text = QStringLiteral("home");
    cmd.isMotion = true;
    cmd.hasExpectedPos = true;
    cmd.expectedPosMm = 0.0;
    enqueueCommand(cmd);
}

void MotorLink::setOrigin()
{
    PendingCommand cmd;
    cmd.text = QStringLiteral("origin");
    enqueueCommand(cmd);
}

void MotorLink::stopMotor()
{
    PendingCommand cmd;
    cmd.text = QStringLiteral("stop");
    enqueueCommand(cmd);
    m_lastStatus.busy = false;
    m_lastStatus.running = false;
}

void MotorLink::requestStatus()
{
    PendingCommand cmd;
    cmd.text = QStringLiteral("status");
    cmd.expectsStatus = true;
    enqueueCommand(cmd);
}

void MotorLink::cancelMotionMonitor()
{
    stopMotionMonitor();
}

void MotorLink::enqueueCommand(const PendingCommand &cmd)
{
    if (!isOpen()) {
        emit commandFinished(cmd.text, false, QStringLiteral("串口未打开"));
        return;
    }
    m_queue.append(cmd);
    if (!m_hasCurrent)
        sendNextCommand();
}

void MotorLink::sendNextCommand()
{
    if (m_hasCurrent || m_queue.isEmpty())
        return;
    m_current = m_queue.takeFirst();
    m_hasCurrent = true;
    m_port->write((m_current.text + "\n").toLatin1());
    m_responseTimer->start();
}

void MotorLink::finishCurrentCommand(bool ok, const QString &detail)
{
    if (!m_hasCurrent)
        return;
    const PendingCommand cmd = m_current;
    m_responseTimer->stop();
    m_hasCurrent = false;

    emit commandFinished(cmd.text, ok, detail);

    if (ok && cmd.text.compare("origin", Qt::CaseInsensitive) == 0) {
        // 原点重设后固件位置基准变化，作废缓存直到下一次 status 刷新
        m_lastStatus.valid = false;
    }

    if (ok && cmd.isMotion)
        startMotionMonitor(cmd.hasExpectedPos, cmd.expectedPosMm);

    sendNextCommand();
}

void MotorLink::startMotionMonitor(bool hasExpectedPos, double expectedPosMm)
{
    m_monitoring = true;
    m_monitorHasExpected = hasExpectedPos;
    m_monitorExpectedPosMm = expectedPosMm;
    m_motionDeadline->start(m_motionTimeoutMs);
    m_motionTimer->start();
    // 立即查询一次，缩短感知延迟
    PendingCommand st;
    st.text = QStringLiteral("status");
    st.expectsStatus = true;
    enqueueCommand(st);
}

void MotorLink::stopMotionMonitor()
{
    m_monitoring = false;
    m_motionTimer->stop();
    m_motionDeadline->stop();
}

void MotorLink::evaluateMotionStatus(const MotorStatus &status)
{
    if (status.busy)
        return;

    stopMotionMonitor();
    if (m_monitorHasExpected
        && qAbs(status.posMm - m_monitorExpectedPosMm) > positionToleranceMm) {
        emit motionFinished(false, status.posMm,
            QString("位置校验失败: 目标%1mm 实际%2mm")
                .arg(m_monitorExpectedPosMm, 0, 'f', 2)
                .arg(status.posMm, 0, 'f', 2));
    } else {
        emit motionFinished(true, status.posMm, QString());
    }
}

