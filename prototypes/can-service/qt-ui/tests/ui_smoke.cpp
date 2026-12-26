#include "../mainwindow.h"
#include "../trendwidget.h"

#include <QApplication>
#include <QEventLoop>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QFontMetrics>
#include <QLineEdit>
#include <QMutex>
#include <QMutexLocker>
#include <QPushButton>
#include <QScrollArea>
#include <QStyle>
#include <QTimer>
#include <QWidget>

#include <cstdio>

static QMutex g_warningMutex;
static QStringList g_qtWarnings;

static void collectQtMessage(QtMsgType type, const QMessageLogContext &context,
                             const QString &message)
{
    Q_UNUSED(context);
    if (type == QtWarningMsg || type == QtCriticalMsg || type == QtFatalMsg) {
        QMutexLocker locker(&g_warningMutex);
        g_qtWarnings.append(message);
        std::fprintf(stderr, "QT_MESSAGE type=%d message=%s\n",
                     static_cast<int>(type), message.toUtf8().constData());
        std::fflush(stderr);
    }
}

static QStringList capturedQtWarnings()
{
    QMutexLocker locker(&g_warningMutex);
    return g_qtWarnings;
}

static bool isThreadShutdownWarning(const QString &message)
{
    return message.contains(QStringLiteral("thread"), Qt::CaseInsensitive) ||
           message.contains(QStringLiteral("killTimer"), Qt::CaseInsensitive) ||
           message.contains(QStringLiteral("Timers cannot"), Qt::CaseInsensitive);
}

static bool check(bool condition, const char *message)
{
    if (!condition)
        std::fprintf(stderr, "FAIL: %s\n", message);
    return condition;
}

static QRect mappedRect(QWidget *ancestor, QWidget *child)
{
    if (!ancestor || !child)
        return QRect();
    return QRect(child->mapTo(ancestor, QPoint(0, 0)), child->size());
}

static bool fullyVisibleIn(QWidget *ancestor, QWidget *child)
{
    return ancestor && child && child->isVisible() &&
           ancestor->rect().contains(mappedRect(ancestor, child));
}

static bool labelTextFits(const QLabel *label)
{
    if (!label || label->text().isEmpty())
        return label != nullptr;
    const QRect content = label->contentsRect();
    const QFontMetrics metrics(label->font());
    if (label->wordWrap())
        return metrics.boundingRect(content, static_cast<int>(label->alignment()) | Qt::TextWordWrap,
                                    label->text()).height() <= content.height();
    return metrics.horizontalAdvance(label->text()) <= content.width() &&
           metrics.height() <= content.height();
}

static void reportLabelGeometry(QWidget *window, QLabel *label, const char *phase)
{
    if (!label) {
        std::fprintf(stderr, "LABEL_GEOMETRY phase=%s label=MISSING\n", phase);
        return;
    }
    const QByteArray name = label->objectName().toUtf8();
    const QByteArray text = label->text().toUtf8();
    const QRect windowRect(label->mapTo(window, QPoint(0, 0)), label->size());
    const QRect content = label->contentsRect();
    const QFontMetrics metrics(label->font());
    const QRect measured = metrics.boundingRect(
        content, static_cast<int>(label->alignment()) |
                     (label->wordWrap() ? Qt::TextWordWrap : 0), label->text());
    std::fprintf(stderr,
                 "LABEL_GEOMETRY phase=%s objectName=%s text=%s visible=%d wordWrap=%d "
                 "widget=%d,%d,%d,%d window=%d,%d,%d,%d content=%d,%d,%d,%d "
                 "advance=%d fontHeight=%d measured=%d,%d,%d,%d\n",
                 phase, name.constData(), text.constData(), label->isVisible() ? 1 : 0,
                 label->wordWrap() ? 1 : 0, label->x(), label->y(), label->width(),
                 label->height(), windowRect.x(), windowRect.y(), windowRect.width(),
                 windowRect.height(), content.x(), content.y(), content.width(),
                 content.height(), metrics.horizontalAdvance(label->text()), metrics.height(),
                 measured.x(), measured.y(), measured.width(), measured.height());
    for (QWidget *ancestor = label->parentWidget(); ancestor && ancestor != window;
         ancestor = ancestor->parentWidget()) {
        if (QScrollArea *scrollArea = qobject_cast<QScrollArea *>(ancestor)) {
            QWidget *viewport = scrollArea->viewport();
            const QRect viewportRect(label->mapTo(viewport, QPoint(0, 0)), label->size());
            std::fprintf(stderr,
                         "LABEL_GEOMETRY phase=%s scrollObject=%s viewportSize=%d,%d "
                         "viewportRect=%d,%d,%d,%d viewportContains=%d\n",
                         phase, scrollArea->objectName().toUtf8().constData(),
                         viewport->width(), viewport->height(), viewportRect.x(),
                         viewportRect.y(), viewportRect.width(), viewportRect.height(),
                         viewport->rect().contains(viewportRect) ? 1 : 0);
        }
    }
}

static void reportWidgetGeometry(QWidget *window, QWidget *widget, const char *phase)
{
    if (!widget) {
        std::fprintf(stderr, "WIDGET_GEOMETRY phase=%s widget=MISSING\n", phase);
        return;
    }
    const QByteArray name = widget->objectName().toUtf8();
    QString widgetLabel;
    if (QPushButton *button = qobject_cast<QPushButton *>(widget))
        widgetLabel = button->text();
    else if (QLabel *label = qobject_cast<QLabel *>(widget))
        widgetLabel = label->text();
    const QByteArray text = widgetLabel.toUtf8();
    const QRect windowRect(widget->mapTo(window, QPoint(0, 0)), widget->size());
    std::fprintf(stderr,
                 "WIDGET_GEOMETRY phase=%s objectName=%s text=%s visible=%d widget=%d,%d,%d,%d "
                 "window=%d,%d,%d,%d windowSize=%d,%d\n",
                 phase, name.constData(), text.constData(), widget->isVisible() ? 1 : 0,
                 widget->x(), widget->y(), widget->width(), widget->height(),
                 windowRect.x(), windowRect.y(), windowRect.width(), windowRect.height(),
                 window->width(), window->height());
    for (QWidget *ancestor = widget->parentWidget(); ancestor && ancestor != window;
         ancestor = ancestor->parentWidget()) {
        if (QScrollArea *scrollArea = qobject_cast<QScrollArea *>(ancestor)) {
            QWidget *viewport = scrollArea->viewport();
            const QRect viewportRect(widget->mapTo(viewport, QPoint(0, 0)), widget->size());
            std::fprintf(stderr,
                         "WIDGET_GEOMETRY phase=%s scrollObject=%s viewportSize=%d,%d "
                         "viewportRect=%d,%d,%d,%d viewportContains=%d\n",
                         phase, scrollArea->objectName().toUtf8().constData(),
                         viewport->width(), viewport->height(), viewportRect.x(),
                         viewportRect.y(), viewportRect.width(), viewportRect.height(),
                         viewport->rect().contains(viewportRect) ? 1 : 0);
        }
    }
}

static bool activateAndWaitUnavailable(RealJointController *controller,
                                       QPushButton *actualMode)
{
    if (!controller || !actualMode || !qgetenv("JOINT_ETHERCAT_IFACE").isEmpty())
        return false;
    bool feedbackObserved = false;
    bool readinessObserved = false;
    QEventLoop loop;
    QTimer timeout;
    timeout.setSingleShot(true);
    auto maybeFinish = [&]() {
        if (feedbackObserved && readinessObserved)
            loop.quit();
    };
    QObject::connect(controller, &IJointController::feedbackUpdated, &loop,
                     [&](const JointFeedback &feedback) {
        if (!feedback.connected && !feedback.feedbackValid)
            feedbackObserved = true;
        maybeFinish();
    });
    QObject::connect(controller, &IJointController::readinessChanged, &loop,
                     [&](bool ready, const QString &reason) {
        if (!ready && reason.contains(QStringLiteral("JOINT_ETHERCAT_IFACE")))
            readinessObserved = true;
        maybeFinish();
    });
    QObject::connect(&timeout, &QTimer::timeout, &loop, &QEventLoop::quit);
    actualMode->click();
    if (!feedbackObserved || !readinessObserved) {
        timeout.start(2000);
        loop.exec();
    }
    return feedbackObserved && readinessObserved;
}

static QPushButton *buttonWithText(MainWindow &window, const QString &text)
{
    const QList<QPushButton *> buttons = window.findChildren<QPushButton *>();
    for (QPushButton *button : buttons) {
        if (button->text() == text)
            return button;
    }
    return nullptr;
}

struct ControlCheck
{
    QString name;
    QWidget *widget;
    bool fullyReachable;
    QRect finalViewportRect;
};

static int runWindowCase(QApplication &app, const QString &outputDirectory,
                         const QSize &targetSize)
{
    int failures = 0;
    int eventLoopResult = -1;
    bool casePassed = true;
    bool caseExecuted = false;
    const QString sizeName = QStringLiteral("%1x%2")
                                 .arg(targetSize.width())
                                 .arg(targetSize.height());
    {
        MainWindow window;
        window.resize(targetSize);
        window.show();
        QTimer::singleShot(150, &app, [&]() {
            caseExecuted = true;
            QWidget *central = window.centralWidget();
            QPushButton *softwareStop = window.findChild<QPushButton *>(
                QStringLiteral("emergencyButton"));
            QScrollArea *controlScroll = window.findChild<QScrollArea *>(
                QStringLiteral("controlScroll"));
            QLineEdit *speedInput = window.findChild<QLineEdit *>(
                QStringLiteral("speedInput"));
            QPushButton *start = window.findChild<QPushButton *>(
                QStringLiteral("startButton"));
            QPushButton *reverse = window.findChild<QPushButton *>(
                QStringLiteral("reverseButton"));
            QPushButton *displayZero = buttonWithText(window, QStringLiteral("◎  位置显示置零"));
            QPushButton *faultReset = buttonWithText(window, QStringLiteral("驱动故障复位"));
            QPushButton *simulation = buttonWithText(window, QStringLiteral("模拟模式"));
            QPushButton *actual = buttonWithText(window, QStringLiteral("实际模式"));
            QLabel *modeNotice = window.findChild<QLabel *>(QStringLiteral("modeNotice"));
            QLabel *positionValue = window.findChild<QLabel *>(QStringLiteral("positionValue"));
            QLabel *speedValue = window.findChild<QLabel *>(QStringLiteral("speedValue"));
            QLabel *errorValue = window.findChild<QLabel *>(QStringLiteral("metricValue"));
            QLabel *statuswordValue = window.findChild<QLabel *>(QStringLiteral("statuswordValue"));
            TrendWidget *trend = window.findChild<TrendWidget *>();

            auto record = [&](bool condition, const char *message) {
                if (!check(condition, message))
                    casePassed = false;
            };
            auto windowBoundsFit = [&]() {
                return window.size() == targetSize && central &&
                       window.contentsRect().contains(central->geometry());
            };
            record(window.size() == targetSize,
                   "window size was expanded beyond the screen target");
            record(central && window.contentsRect().contains(central->geometry()),
                   "central content does not fit the window");
            record(softwareStop && fullyVisibleIn(central, softwareStop),
                   "software stop button is not fully inside the visible central area");
            record(softwareStop && softwareStop->height() >= 48,
                   "software stop button is too small for touch input");
            record(simulation && fullyVisibleIn(central, simulation),
                   "simulation mode button is not fully visible");
            record(actual && fullyVisibleIn(central, actual),
                   "actual mode button is not fully visible");
            record(modeNotice && fullyVisibleIn(central, modeNotice),
                   "mode status notice is not fully visible");
            QPushButton *exitButton = window.findChild<QPushButton *>(QStringLiteral("exitButton"));
            bool labelsFit = true;
            bool longPromptFits = true;
            if (targetSize == QSize(800, 480)) {
                record(positionValue && speedValue && errorValue && statuswordValue && trend,
                       "position, speed, error, statusword, or trend display is missing");
                record(positionValue && fullyVisibleIn(central, positionValue) &&
                       speedValue && fullyVisibleIn(central, speedValue) &&
                       errorValue && fullyVisibleIn(central, errorValue) &&
                       statuswordValue && fullyVisibleIn(central, statuswordValue),
                       "a measurement or status value is outside the visible window");
                record(trend && fullyVisibleIn(central, trend) && trend->width() >= 120 &&
                       trend->height() >= 100,
                       "position/speed trend does not have a usable visible area");
                if (!trend || !fullyVisibleIn(central, trend) || trend->width() < 120 ||
                    trend->height() < 100) {
                    reportWidgetGeometry(&window, trend, "initial-trend");
                    if (trend)
                        reportWidgetGeometry(&window, trend->parentWidget(), "trend-parent");
                }
                for (QLabel *label : window.findChildren<QLabel *>()) {
                    const bool fits = labelTextFits(label);
                    labelsFit = labelsFit && fits;
                    if (!fits)
                        reportLabelGeometry(&window, label, "initial");
                    record(fits, "a visible label is clipped or truncated");
                }
                record(exitButton && fullyVisibleIn(central, exitButton),
                       "exit control is not fully visible");
            }
            record(controlScroll && speedInput && start && reverse && displayZero && faultReset,
                   "scroll area or one of the normal controls is missing");

            bool stopOutsideScroll = softwareStop != nullptr;
            for (QWidget *parent = softwareStop ? softwareStop->parentWidget() : nullptr;
                 parent; parent = parent->parentWidget()) {
                if (qobject_cast<QScrollArea *>(parent))
                    stopOutsideScroll = false;
            }
            record(stopOutsideScroll, "software stop button is inside the scrolling area");

            QList<ControlCheck> controls;
            controls.append({QStringLiteral("speedInput"), speedInput, false, QRect()});
            controls.append({QStringLiteral("startForward"), start, false, QRect()});
            controls.append({QStringLiteral("startReverse"), reverse, false, QRect()});
            controls.append({QStringLiteral("displayZero"), displayZero, false, QRect()});
            controls.append({QStringLiteral("faultReset"), faultReset, false, QRect()});

            if (controlScroll) {
                for (int i = 0; i < controls.size(); ++i) {
                    QWidget *widget = controls[i].widget;
                    if (widget) {
                        controlScroll->ensureWidgetVisible(widget);
                        QCoreApplication::processEvents();
                        controls[i].finalViewportRect = mappedRect(
                            controlScroll->viewport(), widget);
                        controls[i].fullyReachable = fullyVisibleIn(
                            controlScroll->viewport(), widget);
                    }
                    record(controls[i].fullyReachable,
                           "a normal input or control is not fully reachable by scrolling");
                    if (!controls[i].fullyReachable) {
                        reportWidgetGeometry(&window, widget, "scroll-reachability");
                        if (controlScroll)
                            reportWidgetGeometry(&window, controlScroll->viewport(),
                                                 "scroll-viewport");
                    }
                }
                controlScroll->ensureWidgetVisible(speedInput);
                QCoreApplication::processEvents();
            }

            if (targetSize == QSize(800, 480)) {
                auto waitMs = [](int milliseconds) {
                    QEventLoop loop;
                    QTimer::singleShot(milliseconds, &loop, &QEventLoop::quit);
                    loop.exec();
                };
                QLabel *stateValue = window.findChild<QLabel *>(QStringLiteral("stateValue"));
                RealJointController *real = window.findChild<RealJointController *>();
                record(stateValue && real, "simulation or actual feedback controller is missing");
                if (start && simulation && actual && stateValue && real && modeNotice &&
                    statuswordValue && trend) {
                    start->click();
                    QCoreApplication::processEvents();
                    record(stateValue->text() == QStringLiteral("运行中") &&
                           statuswordValue->text() == QStringLiteral("0x0000") &&
                           fullyVisibleIn(central, stateValue) &&
                           fullyVisibleIn(central, statuswordValue) && windowBoundsFit(),
                           "simulated run did not update state and valid statusword");

                    const bool unavailableObserved = activateAndWaitUnavailable(real, actual);
                    record(unavailableObserved,
                           "actual worker did not publish bounded unavailable feedback/readiness");
                    if (unavailableObserved) {
                        JointFeedback feedback;
                        feedback.connected = true;
                        feedback.feedbackValid = true;
                        feedback.motionFault = true;
                        feedback.statusword = 0x0008;
                        feedback.errorCode = 0x1234;
                        real->feedbackUpdated(feedback);
                        QCoreApplication::processEvents();
                        record(stateValue->text() == QStringLiteral("故障锁存") &&
                               statuswordValue->text() == QStringLiteral("0x0008") &&
                               fullyVisibleIn(central, stateValue) &&
                               fullyVisibleIn(central, statuswordValue) && windowBoundsFit(),
                               "valid fault feedback did not display within the 800x480 layout");

                        real->readinessChanged(false, QStringLiteral(
                            "EtherCAT反馈已过期或无效，请确认从站连接、PDO映射长度、WKC、反馈新鲜度和驱动器状态后，再重新进入实际控制模式。"));
                        QCoreApplication::processEvents();
                        longPromptFits = labelTextFits(modeNotice);
                        if (!longPromptFits || !fullyVisibleIn(central, modeNotice))
                            reportLabelGeometry(&window, modeNotice, "long-mode-notice");
                        record(longPromptFits && fullyVisibleIn(central, modeNotice) &&
                               windowBoundsFit(),
                               "long mode status prompt is clipped at 800x480");
                        for (QLabel *label : window.findChildren<QLabel *>()) {
                            const bool fits = labelTextFits(label);
                            if (!fits)
                                reportLabelGeometry(&window, label, "fault-long-prompt");
                            record(fits, "a label is clipped after fault/long-prompt feedback");
                        }
                        feedback.feedbackValid = false;
                        feedback.ready = false;
                        real->feedbackUpdated(feedback);
                        QCoreApplication::processEvents();
                        record(statuswordValue->text() == QStringLiteral("—"),
                               "stale feedback retained a statusword at 800x480");
                        record(windowBoundsFit() && fullyVisibleIn(central, statuswordValue),
                               "window or status value exceeded bounds for stale feedback");

                        simulation->click();
                        record(statuswordValue->text() == QStringLiteral("—"),
                               "mode switch retained statusword at 800x480");
                        start->click();
                        waitMs(120);
                        record(stateValue->text() == QStringLiteral("运行中") &&
                               fullyVisibleIn(central, stateValue) && trend->width() >= 120 &&
                               trend->height() >= 100 && windowBoundsFit(),
                               "simulation did not resume with visible status/trend layout");
                        for (QLabel *label : window.findChildren<QLabel *>()) {
                            const bool fits = labelTextFits(label);
                            if (!fits)
                                reportLabelGeometry(&window, label, "simulated-running");
                            record(fits, "a label is clipped during simulated running state");
                        }
                    }
                }
            }

            QJsonArray controlResults;
            for (const ControlCheck &item : controls) {
                QJsonObject control;
                control.insert(QStringLiteral("name"), item.name);
                control.insert(QStringLiteral("fullyReachable"), item.fullyReachable);
                control.insert(QStringLiteral("viewportRect"), QJsonArray{
                    item.finalViewportRect.x(), item.finalViewportRect.y(),
                    item.finalViewportRect.width(), item.finalViewportRect.height()});
                controlResults.append(control);
            }

            const QString imagePath = outputDirectory + QStringLiteral("/ui-") + sizeName +
                                      QStringLiteral(".png");
            record(window.grab().save(imagePath, "PNG"),
                   "could not save the requested layout screenshot");

            QJsonObject result;
            result.insert(QStringLiteral("case"), sizeName);
            result.insert(QStringLiteral("passed"), casePassed);
            result.insert(QStringLiteral("windowWidth"), window.width());
            result.insert(QStringLiteral("windowHeight"), window.height());
            result.insert(QStringLiteral("softwareStopVisible"),
                          softwareStop && fullyVisibleIn(central, softwareStop));
            result.insert(QStringLiteral("softwareStopOutsideScroll"), stopOutsideScroll);
            result.insert(QStringLiteral("modeButtonsFullyVisible"),
                          simulation && actual && fullyVisibleIn(central, simulation) &&
                          fullyVisibleIn(central, actual));
            result.insert(QStringLiteral("modeNoticeFullyVisible"),
                          modeNotice && fullyVisibleIn(central, modeNotice));
            if (targetSize == QSize(800, 480)) {
                result.insert(QStringLiteral("labelsFit"), labelsFit);
                result.insert(QStringLiteral("longPromptFits"), longPromptFits);
                result.insert(QStringLiteral("trendVisible"), trend && fullyVisibleIn(central, trend));
                result.insert(QStringLiteral("trendWidth"), trend ? trend->width() : 0);
                result.insert(QStringLiteral("trendHeight"), trend ? trend->height() : 0);
                result.insert(QStringLiteral("exitVisible"),
                              exitButton && fullyVisibleIn(central, exitButton));
            }
            result.insert(QStringLiteral("controls"), controlResults);
            result.insert(QStringLiteral("screenshot"), imagePath);
            QFile jsonFile(outputDirectory + QStringLiteral("/ui-") + sizeName +
                           QStringLiteral(".json"));
            if (!jsonFile.open(QIODevice::WriteOnly | QIODevice::Truncate) ||
                jsonFile.write(QJsonDocument(result).toJson(QJsonDocument::Indented)) < 0) {
                record(false, "could not save layout results");
            }
            if (jsonFile.isOpen())
                jsonFile.close();
            window.close();
        });
        eventLoopResult = app.exec();
    }

    if (!caseExecuted) {
        casePassed = false;
        std::fprintf(stderr, "FAIL: case %s did not execute its timed UI assertions\n",
                     sizeName.toUtf8().constData());
    }

    const QStringList messages = capturedQtWarnings();
    bool threadWarningFound = false;
    for (const QString &message : messages) {
        std::fprintf(stderr, "QT_WARNING: %s\n", message.toUtf8().constData());
        if (isThreadShutdownWarning(message))
            threadWarningFound = true;
    }
    const bool normalClose = eventLoopResult == 0;
    if (!normalClose)
        casePassed = false;
    if (threadWarningFound)
        casePassed = false;
    if (!casePassed)
        ++failures;

    std::printf("CASE %s app.exec=%d window_destructor=completed warnings=%d thread_warning=%d failures=%d\n",
                sizeName.toUtf8().constData(), eventLoopResult, messages.size(),
                threadWarningFound ? 1 : 0, failures);
    return failures;
}

int main(int argc, char **argv)
{
    qInstallMessageHandler(collectQtMessage);
    qputenv("QT_QPA_PLATFORM", "offscreen");
    qunsetenv("JOINT_ETHERCAT_IFACE");
    QApplication app(argc, argv);
    app.setApplicationName(QStringLiteral("EtherCAT Joint Motor Console"));
    app.setStyle(QStringLiteral("Fusion"));
    const QString styleName = app.style()->objectName();
    std::printf("APP_STYLE objectName=%s applicationName=%s\n",
                styleName.toUtf8().constData(),
                app.applicationName().toUtf8().constData());
    if (styleName.compare(QStringLiteral("fusion"), Qt::CaseInsensitive) != 0) {
        std::fprintf(stderr, "FAIL: production Fusion style was not selected\n");
        return 2;
    }
    if (!qgetenv("JOINT_ETHERCAT_IFACE").isEmpty()) {
        std::fprintf(stderr, "FAIL: EtherCAT interface unexpectedly configured\n");
        return 2;
    }
    if (argc != 2 && argc != 3) {
        std::fprintf(stderr, "Usage: %s OUTPUT_DIRECTORY [800x480]\n", argv[0]);
        return 2;
    }
    const QString outputDirectory = QString::fromLocal8Bit(argv[1]);
    int failures = 0;
    const bool focused800 = argc == 3 && QString::fromLocal8Bit(argv[2]) == QStringLiteral("800x480");
    if (argc == 3 && !focused800) {
        std::fprintf(stderr, "Unsupported focused case: %s\n", argv[2]);
        return 2;
    }
    if (focused800) {
        failures += runWindowCase(app, outputDirectory, QSize(800, 480));
    } else {
        failures += runWindowCase(app, outputDirectory, QSize(1024, 600));
        failures += runWindowCase(app, outputDirectory, QSize(1280, 800));
    }
    std::printf("NORMAL_CLOSE_COMPLETED cases=%d failures=%d\n", focused800 ? 1 : 2, failures);
    return failures == 0 ? 0 : 1;
}


