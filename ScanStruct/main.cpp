#include "mainwindow.h"

#include <QApplication>
#include <QScreen>

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);
    MainWindow w;
    // 窗口居中显示
    QScreen *screen = a.primaryScreen();
    if (screen) {
        QRect sg = screen->availableGeometry();
        w.move((sg.width() - w.width()) / 2, (sg.height() - w.height()) / 2);
    }
    w.show();
    return a.exec();
}
