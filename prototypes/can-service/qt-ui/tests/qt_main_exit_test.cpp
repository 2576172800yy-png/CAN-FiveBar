#include "../mainwindow.h"

#include <QApplication>
#include <QCoreApplication>
#include <QMutex>
#include <QMutexLocker>
#include <QTimer>
#include <QWidget>

#include <cstdio>

namespace {
QStringList warnings;
QMutex warningMutex;
bool timedCloseRan = false;

void collectMessage(QtMsgType type, const QMessageLogContext &context,
                    const QString &message)
{
    Q_UNUSED(context);
    if (type == QtWarningMsg || type == QtCriticalMsg || type == QtFatalMsg) {
        QMutexLocker locker(&warningMutex);
        warnings.append(message);
        std::fprintf(stderr, "QT_MESSAGE type=%d message=%s\n",
                     static_cast<int>(type), message.toUtf8().constData());
        std::fflush(stderr);
    }
}

bool shutdownWarning(const QString &message)
{
    return message.contains(QStringLiteral("thread"), Qt::CaseInsensitive) ||
           message.contains(QStringLiteral("killTimer"), Qt::CaseInsensitive) ||
           message.contains(QStringLiteral("Timers cannot"), Qt::CaseInsensitive);
}

QStringList capturedWarnings()
{
    QMutexLocker locker(&warningMutex);
    return warnings;
}
} // namespace

int closeAttempts = 0;

void closeProductionWindowWhenVisible()
{
    const QWidgetList windows = QApplication::topLevelWidgets();
    for (QWidget *window : windows) {
        if (window->isVisible()) {
            timedCloseRan = true;
            window->close();
            return;
        }
    }
    if (++closeAttempts < 20) {
        QTimer::singleShot(50, QCoreApplication::instance(),
                           closeProductionWindowWhenVisible);
    }
}

void scheduleProductionWindowClose()
{
    QTimer::singleShot(100, QCoreApplication::instance(),
                       closeProductionWindowWhenVisible);
}
Q_COREAPP_STARTUP_FUNCTION(scheduleProductionWindowClose)

#define main p005_production_main
#include "../main.cpp"
#undef main

int main(int argc, char **argv)
{
    qputenv("QT_QPA_PLATFORM", "offscreen");
    qunsetenv("JOINT_ETHERCAT_IFACE");
    qInstallMessageHandler(collectMessage);
    const int productionMainResult = p005_production_main(argc, argv);

    bool shutdownWarningFound = false;
    const QStringList messages = capturedWarnings();
    for (const QString &message : messages) {
        if (shutdownWarning(message))
            shutdownWarningFound = true;
    }
    const bool appDestroyed = QCoreApplication::instance() == nullptr;
    const bool passed = timedCloseRan && productionMainResult == 0 &&
                        appDestroyed && !shutdownWarningFound;
    std::printf("QT_MAIN_EXIT_TEST startup_timer=%s close=%s production_main=%d "
                "app_destroyed=%d window_controller_destructors=completed "
                "warning_count=%d shutdown_warning=%d result=%s\n",
                closeAttempts < 20 ? "armed" : "expired",
                timedCloseRan ? "completed" : "NOT_RUN",
                productionMainResult, appDestroyed ? 1 : 0,
                messages.size(), shutdownWarningFound ? 1 : 0,
                passed ? "PASS" : "FAIL");
    return passed ? 0 : 1;
}
