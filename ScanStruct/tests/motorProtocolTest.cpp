#include "motorLink.h"

#include <QCoreApplication>
#include <iostream>
#include <vector>

namespace {

int g_failures = 0;

void check(bool cond, const char *message)
{
    if (!cond) {
        std::cerr << "FAIL: " << message << "\n";
        ++g_failures;
    }
}

void testTakeLines()
{
    QByteArray buf;

    buf = QByteArray("moveabs 50\r\nOK moveabs\r\n");
    QStringList lines = MotorProtocol::takeLines(&buf);
    check(lines.size() == 2, "CRLF should split into two lines");
    check(lines[0] == "moveabs 50" && lines[1] == "OK moveabs", "CRLF line contents");
    check(buf.isEmpty(), "CRLF buffer should be fully consumed");

    buf = QByteArray("move 10\rERR move failed\n");
    lines = MotorProtocol::takeLines(&buf);
    check(lines.size() == 2, "CR and LF are both terminators");
    check(lines[0] == "move 10" && lines[1] == "ERR move failed", "CR/LF line contents");

    // 半行留在缓冲
    buf = QByteArray("OK sta");
    lines = MotorProtocol::takeLines(&buf);
    check(lines.isEmpty(), "partial line should not be emitted");
    check(buf == "OK sta", "partial line should stay in buffer");
    buf.append("rt\r\n");
    lines = MotorProtocol::takeLines(&buf);
    check(lines.size() == 1 && lines[0] == "OK start", "completed line after append");

    // 空行丢弃
    buf = QByteArray("\r\n\r\nhome\n\n");
    lines = MotorProtocol::takeLines(&buf);
    check(lines.size() == 1 && lines[0] == "home", "empty lines should be dropped");
}

void testClassify()
{
    check(MotorProtocol::classifyResponse("OK move") == MotorProtocol::ResponseKind::Ok, "OK prefix");
    check(MotorProtocol::classifyResponse("ok speed=800") == MotorProtocol::ResponseKind::Ok, "OK case-insensitive");
    check(MotorProtocol::classifyResponse("ERR motor busy") == MotorProtocol::ResponseKind::Error, "ERR prefix");
    check(MotorProtocol::classifyResponse("running=0 busy=0 dir=cw speed=400 pos=0.00mm") == MotorProtocol::ResponseKind::Status, "status line");
    check(MotorProtocol::classifyResponse("Stepper Motor Control Ready!") == MotorProtocol::ResponseKind::Unknown, "banner unknown");
    check(MotorProtocol::classifyResponse("Commands: speed <1-10000>, dir cw|ccw, start, stop, status") == MotorProtocol::ResponseKind::Unknown, "banner second line unknown");
}

void testParseStatus()
{
    MotorStatus st;
    check(MotorProtocol::parseStatusLine("running=0 busy=0 dir=cw speed=400 pos=0.00mm", &st), "normal status parses");
    check(!st.running && !st.busy, "flags parsed");
    check(st.dir == "cw" && st.speedHz == 400, "dir/speed parsed");
    check(st.posMm == 0.0 && st.valid, "pos parsed");

    check(MotorProtocol::parseStatusLine("running=1 busy=1 dir=ccw speed=10000 pos=-12.50mm", &st), "busy/negative status parses");
    check(st.running && st.busy && st.dir == "ccw" && st.speedHz == 10000 && st.posMm == -12.5, "busy/negative values parsed");

    check(!MotorProtocol::parseStatusLine("busy=1 dir=cw speed=400 pos=0.00mm", &st), "missing running= rejected");
    check(!MotorProtocol::parseStatusLine("running=0 busy=0 dir=cw speed=400 pos=abcmm", &st), "non-numeric pos rejected");
    check(!MotorProtocol::parseStatusLine("OK start", &st), "OK line is not a status");
    check(!MotorProtocol::parseStatusLine("", &st), "empty line rejected");
}

void testEchoFilter()
{
    check(MotorProtocol::isEchoLine("moveabs 50", "moveabs 50"), "exact echo matches");
    check(MotorProtocol::isEchoLine("MOVEABS 50", "moveabs 50"), "echo is case-insensitive");
    check(!MotorProtocol::isEchoLine("OK moveabs", "moveabs 50"), "response is not echo");
    check(!MotorProtocol::isEchoLine("moveabs 500", "moveabs 50"), "different command is not echo");
}

} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);

    testTakeLines();
    testClassify();
    testParseStatus();
    testEchoFilter();

    if (g_failures > 0) {
        std::cerr << g_failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "motorProtocolTest passed\n";
    return 0;
}
