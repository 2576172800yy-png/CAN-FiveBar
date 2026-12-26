#include "mainwindow.h"

#include <QApplication>
#ifdef CAN_SERVICE_BACKEND
#include <QMetaObject>
#include <QTimer>
#include <csignal>
namespace {
volatile std::sig_atomic_t exitRequested = 0;
void requestExit(int) { exitRequested = 1; }
}
#endif

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    app.setApplicationName(QStringLiteral("EtherCAT Joint Motor Console"));
    app.setStyle(QStringLiteral("Fusion"));

    MainWindow window;
    window.show();
#ifdef CAN_SERVICE_BACKEND
    if (qgetenv("JOINT_BACKEND") == QByteArray("can_service")) {
        QTimer::singleShot(0, &window, [&window]() {
            QMetaObject::invokeMethod(&window, "selectActualMode");
        });
        std::signal(SIGTERM, requestExit);
        QTimer exitPoll;
        QObject::connect(&exitPoll, &QTimer::timeout, &app, [&app]() {
            if (exitRequested) app.quit();
        });
        exitPoll.start(100);
        return app.exec();
    }
#endif
    return app.exec();
}
