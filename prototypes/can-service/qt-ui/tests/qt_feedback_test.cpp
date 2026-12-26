#include "../mainwindow.h"
#include "../trendwidget.h"
extern "C" {
#include "fake_soem.h"
}

#include <QApplication>
#include <QCoreApplication>
#include <QEventLoop>
#include <QImage>
#include <QLabel>
#include <QPushButton>
#include <QMutex>
#include <QMutexLocker>
#include <QTimer>

#include <cstdio>

namespace {

bool expect(bool condition, const char *message)
{
    if (!condition)
        std::fprintf(stderr, "FAIL: %s\n", message);
    return condition;
}

bool activateAndWaitUnavailable(RealJointController *controller, QPushButton *actualMode)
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

void waitMs(int milliseconds)
{
    QEventLoop loop;
    QTimer::singleShot(milliseconds, &loop, &QEventLoop::quit);
    loop.exec();
}

bool testFeedbackPresentation()
{
    bool passed = true;
    MainWindow window;
    window.show();
    QCoreApplication::processEvents();

    RealJointController *real = window.findChild<RealJointController *>();
    QLabel *mode = window.findChild<QLabel *>(QStringLiteral("modeValue"));
    QLabel *position = window.findChild<QLabel *>(QStringLiteral("positionValue"));
    QLabel *speed = window.findChild<QLabel *>(QStringLiteral("speedValue"));
    QLabel *statusword = window.findChild<QLabel *>(QStringLiteral("statuswordValue"));
    QPushButton *actual = nullptr;
    QPushButton *simulation = nullptr;
    QPushButton *start = window.findChild<QPushButton *>(QStringLiteral("startButton"));
    QPushButton *faultReset = nullptr;
    TrendWidget *trend = window.findChild<TrendWidget *>();
    const QList<QPushButton *> buttons = window.findChildren<QPushButton *>();
    for (QPushButton *button : buttons) {
        if (button->text().contains(QStringLiteral("驱动故障复位")))
            faultReset = button;
    }
    passed &= expect(real && mode && position && speed && statusword && start && faultReset && trend,
                     "production widgets were not discoverable");
    for (QPushButton *button : buttons) {
        if (button->text() == QStringLiteral("实际模式"))
            actual = button;
        else if (button->text() == QStringLiteral("模拟模式"))
            simulation = button;
    }
    passed &= expect(actual != nullptr && simulation != nullptr,
                     "actual or simulation mode button is missing");
    if (!(real && mode && position && speed && statusword && start && faultReset && trend &&
          actual && simulation))
        return false;
    const bool unavailableObserved = activateAndWaitUnavailable(real, actual);
    passed &= expect(unavailableObserved,
                     "actual worker did not publish bounded unavailable feedback/readiness");
    if (!unavailableObserved)
        return false;
    passed &= expect(mode->text() == QStringLiteral("—"),
                     "mode must be unknown before a valid actual sample");

    JointFeedback feedback;
    feedback.connected = true;
    feedback.feedbackValid = true;
    feedback.ready = true;
    feedback.enabled = true;
    feedback.running = true;
    feedback.positionCounts = -2147483647 - 1;
    feedback.velocityCountsPerSecond = 2147483647;
    feedback.statusword = 0x0027;
    feedback.modeLabel = QStringLiteral("速度模式 / -128");
    feedback.backendLabel = QStringLiteral("替身反馈");
    real->feedbackUpdated(feedback);
    real->readinessChanged(true, QString());
    QCoreApplication::processEvents();
    passed &= expect(mode->text() == feedback.modeLabel,
                     "valid feedback mode was not displayed verbatim");
    passed &= expect(statusword->text() == QStringLiteral("0x0027"),
                     "valid statusword was not displayed as four-digit hexadecimal");
    feedback.statusword = 0xABCD;
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    passed &= expect(statusword->text() == QStringLiteral("0xABCD"),
                     "statusword A-F digits were not displayed as uppercase hexadecimal");
    feedback.statusword = 0x0027;
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    passed &= expect(position->text() != QStringLiteral("—") &&
                     speed->text() != QStringLiteral("—"),
                     "valid signed-extreme feedback was hidden");
    passed &= expect(start->isEnabled(), "ready feedback did not enable motion request");
    passed &= expect(!faultReset->isEnabled(), "fault reset enabled without a drive fault");

    QImage twoSamples;
    feedback.positionCounts = -5000;
    feedback.velocityCountsPerSecond = 500;
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    feedback.positionCounts = 5000;
    feedback.velocityCountsPerSecond = -500;
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    twoSamples = trend->grab().toImage();
    feedback.positionCounts = 10000;
    feedback.velocityCountsPerSecond = 1000;
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    const QImage threeSamples = trend->grab().toImage();
    passed &= expect(twoSamples != threeSamples,
                     "valid feedback did not update the production trend");

    feedback.errorCode = 0xBEEF;
    feedback.statusword = 0x0008;
    feedback.motionFault = true;
    feedback.modeLabel = QStringLiteral("速度模式 / 9");
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    passed &= expect(faultReset->isEnabled(),
                     "valid drive fault did not enable the reset request");
    passed &= expect(statusword->text() == QStringLiteral("0x0008"),
                     "valid fault statusword was not displayed");
    simulation->click();
    passed &= expect(statusword->text() == QStringLiteral("—"),
                     "switching to simulation retained the previous real statusword");
    const bool unavailableAfterSwitch = activateAndWaitUnavailable(real, actual);
    passed &= expect(unavailableAfterSwitch,
                     "actual worker unavailable state was not observed after mode switch");
    if (!unavailableAfterSwitch)
        return false;
    passed &= expect(statusword->text() == QStringLiteral("—"),
                     "switching to actual mode retained the previous simulation statusword");
    feedback.feedbackValid = true;
    feedback.connected = true;
    feedback.statusword = 0x0027;
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    passed &= expect(statusword->text() == QStringLiteral("0x0027"),
                     "statusword display did not recover on the next valid sample");
    real->readinessChanged(false, QStringLiteral("测试驱动故障"));
    QCoreApplication::processEvents();
    passed &= expect(!start->isEnabled(),
                     "fault readiness did not disable the motion request");
    const int samplesBeforeInvalid = trend->sampleCount();

    feedback.connected = true;
    feedback.feedbackValid = false;
    feedback.ready = false;
    real->feedbackUpdated(feedback);
    QCoreApplication::processEvents();
    passed &= expect(statusword->text() == QStringLiteral("—"),
                     "stale feedback retained an old statusword");

    feedback.connected = false;
    feedback.feedbackValid = false;
    feedback.ready = false;
    feedback.modeLabel = QStringLiteral("速度模式 / 9");
    real->feedbackUpdated(feedback);
    real->readinessChanged(false, QStringLiteral("测试失效反馈"));
    QCoreApplication::processEvents();
    passed &= expect(mode->text() == QStringLiteral("—"),
                     "invalid feedback retained a reported mode");
    passed &= expect(statusword->text() == QStringLiteral("—"),
                     "invalid or stale feedback retained an old statusword");
    passed &= expect(position->text() == QStringLiteral("—") &&
                     speed->text() == QStringLiteral("—"),
                     "invalid feedback retained measurements");
    passed &= expect(!faultReset->isEnabled(),
                     "invalid feedback left drive reset enabled");
    passed &= expect(!start->isEnabled(),
                     "not-ready feedback left a motion request enabled");
    waitMs(160);
    passed &= expect(trend->sampleCount() == samplesBeforeInvalid,
                     "invalid feedback added a trend sample");

    window.close();
    QCoreApplication::processEvents();
    return passed;
}

bool testFakeWorkerLifecycle()
{
    bool passed = true;
    fake_soem_reset();
    qputenv("JOINT_ETHERCAT_IFACE", "fake0");
    bool readySeen = false;
    bool runRequestSeen = false;
    bool stopRequestSeen = false;
    {
        RealJointController controller;
        QObject::connect(&controller, &RealJointController::commandRequested,
                         &controller, [&runRequestSeen, &stopRequestSeen](qint32 velocity,
                                                                         bool run) {
            if (run && velocity == 500)
                runRequestSeen = true;
            if (!run && velocity == 0)
                stopRequestSeen = true;
        });
        QObject::connect(&controller, &IJointController::feedbackUpdated,
                         &controller, [&readySeen](const JointFeedback &feedback) {
            if (feedback.feedbackValid && feedback.ready &&
                feedback.modeLabel == QStringLiteral("速度模式 / 9"))
                readySeen = true;
        });
        controller.activate();
        QEventLoop loop;
        QTimer timeout;
        timeout.setSingleShot(true);
        QObject::connect(&timeout, &QTimer::timeout, &loop, &QEventLoop::quit);
        QObject::connect(&controller, &IJointController::feedbackUpdated,
                         &loop, [&loop](const JointFeedback &feedback) {
            if (feedback.feedbackValid && feedback.ready)
                loop.quit();
        });
        timeout.start(1000);
        loop.exec();
        passed &= expect(readySeen, "fake-SOEM worker did not publish valid ready feedback");
        passed &= expect(controller.isReady(),
                         "controller readiness did not match its worker snapshot");
        controller.start(500);
        controller.stop();
        passed &= expect(runRequestSeen && stopRequestSeen,
                         "controller did not issue start and stop requests to its worker");
        controller.deactivate();
        QEventLoop closeLoop;
        QTimer closeTimeout;
        closeTimeout.setSingleShot(true);
        QObject::connect(&closeTimeout, &QTimer::timeout,
                         &closeLoop, &QEventLoop::quit);
        QObject::connect(&controller, &IJointController::feedbackUpdated,
                         &closeLoop, [&closeLoop](const JointFeedback &feedback) {
            if (!feedback.connected &&
                feedback.backendLabel == QStringLiteral("实际控制器已关闭"))
                closeLoop.quit();
        });
        closeTimeout.start(1000);
        closeLoop.exec();
    }
    passed &= expect(fake_soem.init_calls == 1u && fake_soem.receive_calls > 0u,
                     "worker did not use the fake-SOEM interface");
    passed &= expect(fake_soem.close_calls == 1u,
                     "worker did not close the fake-SOEM master");
    passed &= expect(fake_soem.sent_count >= 2u &&
                     fake_soem.sent_pdo[fake_soem.sent_count - 1u][0] == 0u &&
                     fake_soem.sent_pdo[fake_soem.sent_count - 1u][1] == 0u &&
                     fake_soem.sent_pdo[fake_soem.sent_count - 1u][6] == 0u &&
                     fake_soem.sent_pdo[fake_soem.sent_count - 1u][7] == 0u &&
                     fake_soem.sent_pdo[fake_soem.sent_count - 1u][8] == 0u &&
                     fake_soem.sent_pdo[fake_soem.sent_count - 1u][9] == 0u &&
                     fake_soem.sent_pdo[fake_soem.sent_count - 1u][10] == 9u,
                     "worker close did not leave a neutral mode-9 PDO");
    qunsetenv("JOINT_ETHERCAT_IFACE");
    return passed;
}

} // namespace

int main(int argc, char **argv)
{
    qputenv("QT_QPA_PLATFORM", "offscreen");
    qunsetenv("JOINT_ETHERCAT_IFACE");
    QApplication app(argc, argv);
    app.setApplicationName(QStringLiteral("EtherCAT Joint Motor Console"));
    app.setStyle(QStringLiteral("Fusion"));
    const bool presentationPassed = testFeedbackPresentation();
    const bool lifecyclePassed = testFakeWorkerLifecycle();
    std::printf("QT_FEEDBACK_TEST presentation=%s worker_fake_soem=%s\n",
                presentationPassed ? "PASS" : "FAIL",
                lifecyclePassed ? "PASS" : "FAIL");
    return presentationPassed && lifecyclePassed ? 0 : 1;
}
