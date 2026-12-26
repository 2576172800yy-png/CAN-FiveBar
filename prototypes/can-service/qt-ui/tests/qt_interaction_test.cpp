#include "../mainwindow.h"

extern "C" {
#include "fake_soem.h"
}

#include <QApplication>
#include <QAbstractButton>
#include <QCoreApplication>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMutex>
#include <QMutexLocker>
#include <QPushButton>
#include <QScrollArea>
#include <QSize>
#include <QStringList>
#include <QTimer>

#include <cstdio>

namespace {

QStringList warnings;
QMutex warningMutex;

void collectWarnings(QtMsgType type, const QMessageLogContext &context,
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

bool check(bool condition, const char *message)
{
    if (!condition)
        std::fprintf(stderr, "FAIL: %s\n", message);
    return condition;
}

void processBriefly(int milliseconds = 40)
{
    QTimer timer;
    timer.setSingleShot(true);
    QObject::connect(&timer, &QTimer::timeout, &QCoreApplication::quit);
    timer.start(milliseconds);
    QCoreApplication::exec();
}

bool insideWindow(QWidget *window, QWidget *widget)
{
    if (!widget || !widget->isVisible())
        return false;
    for (QWidget *ancestor = widget->parentWidget(); ancestor && ancestor != window;
         ancestor = ancestor->parentWidget()) {
        QScrollArea *scrollArea = qobject_cast<QScrollArea *>(ancestor);
        if (scrollArea) {
            QWidget *viewport = scrollArea->viewport();
            const QPoint topLeft = widget->mapTo(viewport, QPoint(0, 0));
            if (!viewport->rect().contains(QRect(topLeft, widget->size())))
                return false;
        }
    }
    const QPoint topLeft = widget->mapTo(window, QPoint(0, 0));
    return window->rect().contains(QRect(topLeft, widget->size()));
}

QString widgetText(QWidget *widget)
{
    if (QAbstractButton *button = qobject_cast<QAbstractButton *>(widget))
        return button->text();
    if (QLabel *label = qobject_cast<QLabel *>(widget))
        return label->text();
    return QString();
}

void reportWidgetGeometry(const char *role, QWidget *window, QWidget *widget)
{
    if (!widget) {
        std::fprintf(stderr, "GEOMETRY role=%s widget=MISSING\n", role);
        return;
    }
    const QRect windowRect(widget->mapTo(window, QPoint(0, 0)), widget->size());
    const QByteArray name = widget->objectName().toUtf8();
    const QByteArray text = widgetText(widget).toUtf8();
    std::fprintf(stderr,
                 "GEOMETRY role=%s objectName=%s text=%s visible=%d widget=%d,%d,%d,%d "
                 "window=%d,%d,%d,%d windowSize=%d,%d\n",
                 role, name.constData(), text.constData(), widget->isVisible() ? 1 : 0,
                 widget->x(), widget->y(), widget->width(), widget->height(),
                 windowRect.x(), windowRect.y(), windowRect.width(), windowRect.height(),
                 window->width(), window->height());
    for (QWidget *ancestor = widget->parentWidget(); ancestor && ancestor != window;
         ancestor = ancestor->parentWidget()) {
        if (QScrollArea *scrollArea = qobject_cast<QScrollArea *>(ancestor)) {
            QWidget *viewport = scrollArea->viewport();
            const QRect viewportRect(widget->mapTo(viewport, QPoint(0, 0)), widget->size());
            std::fprintf(stderr,
                         "GEOMETRY role=%s scrollObject=%s viewportSize=%d,%d "
                         "viewportRect=%d,%d,%d,%d viewportContains=%d\n",
                         role, scrollArea->objectName().toUtf8().constData(),
                         viewport->width(), viewport->height(), viewportRect.x(),
                         viewportRect.y(), viewportRect.width(), viewportRect.height(),
                         viewport->rect().contains(viewportRect) ? 1 : 0);
        }
    }
}

bool hasShutdownWarning()
{
    QMutexLocker locker(&warningMutex);
    for (const QString &message : warnings) {
        if (message.contains(QStringLiteral("thread"), Qt::CaseInsensitive) ||
            message.contains(QStringLiteral("killTimer"), Qt::CaseInsensitive) ||
            message.contains(QStringLiteral("Timers cannot"), Qt::CaseInsensitive))
            return true;
    }
    return false;
}

bool parseWindowSize(const QString &text, QSize *size)
{
    const QStringList parts = text.split(QLatin1Char('x'));
    if (parts.size() != 2 || !size)
        return false;
    bool widthOk = false;
    bool heightOk = false;
    const int width = parts.at(0).toInt(&widthOk);
    const int height = parts.at(1).toInt(&heightOk);
    if (!widthOk || !heightOk || width <= 0 || height <= 0)
        return false;
    *size = QSize(width, height);
    return true;
}

QString sizeText(const QSize &size)
{
    return QStringLiteral("%1x%2").arg(size.width()).arg(size.height());
}

} // namespace

int main(int argc, char **argv)
{
    qputenv("QT_QPA_PLATFORM", "offscreen");
    qunsetenv("JOINT_ETHERCAT_IFACE");
    fake_soem_reset();
    qInstallMessageHandler(collectWarnings);
    QApplication app(argc, argv);
    app.setStyle(QStringLiteral("Fusion"));

    const QStringList arguments = app.arguments();
    QSize targetSize(1024, 600);
    QString screenshotPath;
    int nextArgument = 1;
    if (arguments.size() > 1) {
        QSize parsedSize;
        if (parseWindowSize(arguments.at(1), &parsedSize)) {
            if (parsedSize != QSize(1024, 600) && parsedSize != QSize(800, 480)) {
                std::fprintf(stderr, "FAIL: unsupported target size %s; use 1024x600 or 800x480\n",
                             arguments.at(1).toUtf8().constData());
                return 2;
            }
            targetSize = parsedSize;
            nextArgument = 2;
        } else {
            // Preserve the original optional screenshot-only invocation.
            screenshotPath = arguments.at(1);
            nextArgument = 2;
        }
    }
    if (arguments.size() > nextArgument)
        screenshotPath = arguments.at(nextArgument);
    if (arguments.size() > nextArgument + 1) {
        std::fprintf(stderr,
                     "Usage: %s [1024x600|800x480] [screenshot.png]\n",
                     argv[0]);
        return 2;
    }

    bool passed = true;
    MainWindow *window = new MainWindow;
    window->resize(targetSize);
    window->show();
    processBriefly();

    SimJointController *sim = window->findChild<SimJointController *>();
    QLineEdit *speedInput = window->findChild<QLineEdit *>(QStringLiteral("speedInput"));
    QPushButton *forward = window->findChild<QPushButton *>(QStringLiteral("startButton"));
    QPushButton *reverse = window->findChild<QPushButton *>(QStringLiteral("reverseButton"));
    QPushButton *stop = window->findChild<QPushButton *>(QStringLiteral("emergencyButton"));
    QPushButton *exitButton = window->findChild<QPushButton *>(QStringLiteral("exitButton"));
    QLabel *notice = window->findChild<QLabel *>(QStringLiteral("modeNotice"));
    QPushButton *actualMode = nullptr;
    QPushButton *simulationMode = nullptr;
    const QList<QPushButton *> buttons = window->findChildren<QPushButton *>();
    for (QPushButton *button : buttons) {
        if (button->text() == QStringLiteral("实际模式"))
            actualMode = button;
        else if (button->text() == QStringLiteral("模拟模式"))
            simulationMode = button;
    }
    passed &= check(sim && speedInput && forward && reverse && stop && exitButton &&
                    notice && actualMode && simulationMode,
                    "production controls could not be found");
    if (!(sim && speedInput && forward && reverse && stop && exitButton &&
          notice && actualMode && simulationMode)) {
        window->close();
        delete window;
        return 1;
    }

    passed &= check(notice->text().contains(QStringLiteral("未连接从站")),
                    "simulation notice does not state that no slave is connected");
    const bool targetSizePassed = window->size() == targetSize;
    passed &= check(targetSizePassed,
                    "window did not retain the requested target size");
    const bool forwardVisible = insideWindow(window, forward);
    const bool reverseVisible = insideWindow(window, reverse);
    const bool stopVisible = insideWindow(window, stop);
    const bool exitVisible = insideWindow(window, exitButton);
    if (!forwardVisible)
        reportWidgetGeometry("forward", window, forward);
    if (!reverseVisible)
        reportWidgetGeometry("reverse", window, reverse);
    if (!stopVisible)
        reportWidgetGeometry("software-stop", window, stop);
    if (!exitVisible)
        reportWidgetGeometry("exit", window, exitButton);
    const bool primaryControlsVisible = forwardVisible && reverseVisible &&
                                        stopVisible && exitVisible;
    passed &= check(forwardVisible, "forward direction control is clipped or outside the window");
    passed &= check(reverseVisible, "reverse direction control is clipped or outside the window");
    passed &= check(stopVisible, "software-stop control is outside the visible window");
    passed &= check(exitVisible, "exit control is outside the visible window");
    passed &= check(forward->height() >= 48 && reverse->height() >= 48 &&
                    stop->height() >= 48 && exitButton->height() >= 48,
                    "a primary touch button is smaller than 48 pixels high");

    qint32 lastSimulatedVelocity = 0;
    QObject::connect(sim, &IJointController::feedbackUpdated, &app,
                     [&lastSimulatedVelocity](const JointFeedback &feedback) {
        lastSimulatedVelocity = feedback.velocityCountsPerSecond;
    });

    speedInput->setText(QStringLiteral("1"));
    forward->click();
    bool inputValidationPassed = lastSimulatedVelocity == 1;
    passed &= check(inputValidationPassed, "minimum accepted speed was rejected");
    speedInput->setText(QStringLiteral("20000"));
    reverse->click();
    const bool maximumAccepted = lastSimulatedVelocity == -20000;
    inputValidationPassed = inputValidationPassed && maximumAccepted;
    passed &= check(maximumAccepted, "maximum accepted reverse speed was rejected");
    stop->click();
    passed &= check(lastSimulatedVelocity == 0, "software stop did not stop simulation data");

    const QStringList invalidInputs = QStringList()
        << QString() << QStringLiteral("0") << QStringLiteral("-1")
        << QStringLiteral("20001") << QStringLiteral("not-a-number");
    for (const QString &input : invalidInputs) {
        speedInput->setText(input);
        forward->click();
        const bool rejected = lastSimulatedVelocity == 0;
        inputValidationPassed = inputValidationPassed && rejected;
        passed &= check(rejected,
                        "invalid speed input started simulated motion");
    }

    speedInput->setText(QStringLiteral("500"));
    forward->click();
    simulationMode->click();
    const bool repeatedSimulationStops = lastSimulatedVelocity == 0;
    passed &= check(repeatedSimulationStops,
                    "reselecting simulation mode restored the previous speed");

    speedInput->setText(QStringLiteral("500"));
    forward->click();
    actualMode->click();
    processBriefly(100);
    const bool actualModeLocked = !forward->isEnabled() && !reverse->isEnabled();
    passed &= check(actualModeLocked,
                    "actual mode without a configured interface left motion enabled");
    const bool actualModeNoSoem = fake_soem.init_calls == 0u &&
                                  fake_soem.send_calls == 0u &&
                                  fake_soem.receive_calls == 0u;
    passed &= check(actualModeNoSoem,
                    "actual mode without an interface called fake SOEM initialization");
    const bool simulationStopsOnActualSwitch = lastSimulatedVelocity == 0;
    passed &= check(simulationStopsOnActualSwitch,
                    "switching to actual mode did not stop the previous simulation target");
    simulationMode->click();
    const bool simulationReturnsStopped = lastSimulatedVelocity == 0;
    passed &= check(simulationReturnsStopped,
                    "returning to simulation restored an old motion target");

    if (!screenshotPath.isEmpty()) {
        const bool saved = window->grab().save(screenshotPath, "PNG");
        passed &= check(saved, "could not save the interaction screenshot");
    }

    speedInput->setText(QStringLiteral("500"));
    forward->click();
    exitButton->click();
    const bool exitButtonClosed = !window->isVisible();
    const bool simulationStopsOnClose = lastSimulatedVelocity == 0;
    passed &= check(simulationStopsOnClose,
                    "normal close did not stop the simulated motion target");
    passed &= check(exitButtonClosed, "visible exit button did not close the window");
    delete window;
    window = nullptr;
    processBriefly();
    const bool normalCloseNoShutdownWarning = !hasShutdownWarning();
    passed &= check(normalCloseNoShutdownWarning,
                    "window destruction reported a worker thread or timer shutdown warning");

    MainWindow *escapeWindow = new MainWindow;
    escapeWindow->resize(targetSize);
    escapeWindow->show();
    escapeWindow->activateWindow();
    processBriefly();
    QWidget *focus = escapeWindow->findChild<QLineEdit *>(QStringLiteral("speedInput"));
    if (focus)
        focus->setFocus();
    QCoreApplication::processEvents();
    const bool escapeFocusEstablished = focus && focus->hasFocus() &&
                                        escapeWindow->isActiveWindow();
    passed &= check(escapeFocusEstablished,
                    "Escape test did not establish focus in an active window");
    QKeyEvent escapePress(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QKeyEvent escapeRelease(QEvent::KeyRelease, Qt::Key_Escape, Qt::NoModifier);
    if (focus) {
        QApplication::sendEvent(focus, &escapePress);
        QApplication::sendEvent(focus, &escapeRelease);
    }
    processBriefly();
    const bool escapeClosed = !escapeWindow->isVisible();
    passed &= check(escapeClosed, "Escape did not close the window");
    delete escapeWindow;
    escapeWindow = nullptr;
    processBriefly();
    const bool escapeNoShutdownWarning = !hasShutdownWarning();
    passed &= check(escapeNoShutdownWarning,
                    "Escape close destruction reported a worker thread or timer warning");

    const bool noSoemCalls = fake_soem.init_calls == 0u &&
                             fake_soem.send_calls == 0u &&
                             fake_soem.receive_calls == 0u;
    passed &= check(noSoemCalls,
                    "UI-only interaction unexpectedly initialized SOEM");
    const QByteArray targetSizeUtf8 = sizeText(targetSize).toUtf8();
    std::printf("QT_INTERACTION_TEST size=%s layout=%s simulation=%s input_validation=%s "
                "actual_mode_no_iface=%s normal_close=%s escape=%s result=%s\n",
                targetSizeUtf8.constData(),
                targetSizePassed && primaryControlsVisible ? "PASS" : "FAIL",
                repeatedSimulationStops && simulationStopsOnActualSwitch &&
                        simulationReturnsStopped && simulationStopsOnClose
                    ? "PASS" : "FAIL",
                inputValidationPassed ? "PASS" : "FAIL",
                actualModeLocked && actualModeNoSoem && noSoemCalls ? "PASS" : "FAIL",
                exitButtonClosed && normalCloseNoShutdownWarning ? "PASS" : "FAIL",
                escapeFocusEstablished && escapeClosed && escapeNoShutdownWarning
                    ? "PASS" : "FAIL",
                passed ? "PASS" : "FAIL");
    return passed ? 0 : 1;
}
