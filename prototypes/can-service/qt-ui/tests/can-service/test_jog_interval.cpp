/* b34-c02：按住键的本地间隔预判（服务端仍是权威）。
 *
 * 验收（卡片 §4）：Qt 在按下按住键时本地预判并显示剩余毫秒；服务端拒绝时
 * 显示服务端文案（含剩余毫秒）。本测试用 TCP 替身驱动真实 MainWindow，
 * 不访问 CAN 硬件、不接板。
 *
 * 三个用例：
 *  1) S16_JOG_INTERVAL_MS=600 生效：间隔内按下不再发 jog_hold，状态栏带「还需」；
 *     等过 600 ms 后放行。
 *  2) 越界 2500 回默认 1000 ms：等 1050 ms 才放行（若错按 2500 仍会拦）。
 *  3) 服务端 ok:false + E_JOG_INTERVAL 文案原样上状态栏。
 */
#include <QtTest>
#include <QTcpServer>
#include <QTcpSocket>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPushButton>
#include <QStatusBar>
#include "../../mainwindow.h"
#include "../../servicejointcontroller.h"

namespace {

class Stub
{
public:
    QTcpServer server;
    QList<QJsonObject> requests;
    QByteArray buffer;
    bool failHold = false;
    QString failMessage;

    bool listen()
    {
        if (!server.listen(QHostAddress::LocalHost, 0)) return false;
        QObject::connect(&server, &QTcpServer::newConnection, &server, [this]() {
            QTcpSocket *peer = server.nextPendingConnection();
            QObject::connect(peer, &QTcpSocket::readyRead, peer, [this, peer]() {
                buffer += peer->readAll();
                while (buffer.contains('\n')) {
                    const int at = buffer.indexOf('\n');
                    const QJsonObject req = QJsonDocument::fromJson(buffer.left(at)).object();
                    buffer.remove(0, at + 1);
                    const QString type = req.value(QStringLiteral("type")).toString();
                    if (type == QStringLiteral("jog_hold") || type == QStringLiteral("jog_release"))
                        requests.append(req);
                    QJsonObject axis{{QStringLiteral("counts"), 0},
                                     {QStringLiteral("angle_deg"), 0.0},
                                     {QStringLiteral("mode"), 0},
                                     {QStringLiteral("duty"), 0},
                                     {QStringLiteral("fault"), 0}};
                    QJsonObject payload{{QStringLiteral("feedback_fresh"), true},
                                        {QStringLiteral("axes"),
                                         QJsonObject{{QStringLiteral("A"), axis},
                                                     {QStringLiteral("B"), axis}}}};
                    QJsonObject reply{{QStringLiteral("id"), req.value(QStringLiteral("id"))},
                                      {QStringLiteral("type"), type},
                                      {QStringLiteral("ok"), true},
                                      {QStringLiteral("payload"), payload}};
                    if (failHold && type == QStringLiteral("jog_hold")) {
                        reply.insert(QStringLiteral("ok"), false);
                        reply.insert(QStringLiteral("error"),
                                     QJsonObject{{QStringLiteral("code"), QStringLiteral("E_JOG_INTERVAL")},
                                                 {QStringLiteral("message"), failMessage}});
                    }
                    peer->write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n');
                }
            });
        });
        return true;
    }

    void setEnvironment() const
    {
        qputenv("JOINT_SERVICE_URL",
                QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
        qputenv("JOINT_BACKEND", "can_service");
        qputenv("JOINT_UI_GEOMETRY", "1");
        qputenv("S16_UI_METRICS", "1");
    }
};

QPushButton *actualModeButton(MainWindow &window)
{
    for (QPushButton *button : window.findChildren<QPushButton *>())
        if (button->text() == QStringLiteral("实际模式")) return button;
    return nullptr;
}

} // namespace

class JogIntervalTest : public QObject
{
    Q_OBJECT
private slots:
    void localPrecheckUsesEnvironmentInterval();
    void outOfRangeFallsBackToOneSecond();
    void serverRejectionIsShownVerbatim();
};

void JogIntervalTest::localPrecheckUsesEnvironmentInterval()
{
    Stub stub;
    QVERIFY(stub.listen());
    stub.setEnvironment();
    qputenv("S16_JOG_INTERVAL_MS", "600");
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    QPushButton *actual = actualModeButton(window);
    QVERIFY(actual);
    QTest::mouseClick(actual, Qt::LeftButton);
    ServiceJointController *controller = window.findChild<ServiceJointController *>();
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *aForward = window.findChild<QPushButton *>(QStringLiteral("aForwardButton"));
    QVERIFY(aForward);

    QTest::mousePress(aForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 1);
    QCOMPARE(stub.requests.at(0).value(QStringLiteral("type")).toString(),
             QStringLiteral("jog_hold"));
    QTest::mouseRelease(aForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 2);
    QCOMPARE(stub.requests.at(1).value(QStringLiteral("type")).toString(),
             QStringLiteral("jog_release"));

    /* 立刻再按：600 ms 未到，本地预判应拦下，一个 jog_hold 都不能发。 */
    QTest::mousePress(aForward, Qt::LeftButton);
    QTest::qWait(60);
    QCOMPARE(stub.requests.size(), 2);
    const QString localHint = window.statusBar()->currentMessage();
    qInfo() << "LOCAL_PRECHECK_MESSAGE" << localHint;
    QVERIFY2(localHint.contains(QStringLiteral("还需")), qPrintable(localHint));
    QVERIFY2(localHint.contains(QStringLiteral("0.6 秒")), qPrintable(localHint));
    QTest::mouseRelease(aForward, Qt::LeftButton);
    QTest::qWait(60);
    QCOMPARE(stub.requests.size(), 2);

    /* 等过 600 ms 再按：放行，服务端收到新的 jog_hold。 */
    QTest::qWait(650);
    QTest::mousePress(aForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 3);
    QCOMPARE(stub.requests.at(2).value(QStringLiteral("type")).toString(),
             QStringLiteral("jog_hold"));
    QTest::mouseRelease(aForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 4);
    qInfo() << "ASSERT_LOCAL_PRECHECK_ENV600 PASS";
    window.close();
    QTest::qWait(100);
}

void JogIntervalTest::outOfRangeFallsBackToOneSecond()
{
    Stub stub;
    QVERIFY(stub.listen());
    stub.setEnvironment();
    /* 2500 超出 600–2000：服务端与界面都回默认 1000 ms。 */
    qputenv("S16_JOG_INTERVAL_MS", "2500");
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    QPushButton *actual = actualModeButton(window);
    QVERIFY(actual);
    QTest::mouseClick(actual, Qt::LeftButton);
    ServiceJointController *controller = window.findChild<ServiceJointController *>();
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *bForward = window.findChild<QPushButton *>(QStringLiteral("bForwardButton"));
    QVERIFY(bForward);

    QTest::mousePress(bForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 1);
    QTest::mouseRelease(bForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 2);

    /* 1050 ms 后按下：若真按 2500 生效还会拦，回默认 1000 时应放行。 */
    QTest::qWait(1050);
    QTest::mousePress(bForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 3);
    QCOMPARE(stub.requests.at(2).value(QStringLiteral("type")).toString(),
             QStringLiteral("jog_hold"));
    QTest::mouseRelease(bForward, Qt::LeftButton);
    QTRY_COMPARE(stub.requests.size(), 4);
    qInfo() << "ASSERT_OUT_OF_RANGE_FALLBACK_1000 PASS";
    window.close();
    QTest::qWait(100);
}

void JogIntervalTest::serverRejectionIsShownVerbatim()
{
    Stub stub;
    QVERIFY(stub.listen());
    stub.setEnvironment();
    stub.failHold = true;
    stub.failMessage = QStringLiteral("两次按住至少间隔 1.0 秒，还需 320 ms");
    qputenv("S16_JOG_INTERVAL_MS", "1000");
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    QPushButton *actual = actualModeButton(window);
    QVERIFY(actual);
    QTest::mouseClick(actual, Qt::LeftButton);
    ServiceJointController *controller = window.findChild<ServiceJointController *>();
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *aReverse = window.findChild<QPushButton *>(QStringLiteral("aReverseButton"));
    QVERIFY(aReverse);

    QTest::mousePress(aReverse, Qt::LeftButton);
    /* 服务端回 ok:false 后界面当场 endHold()，因此会看到两条报文：
     * jog_hold（被拒）与随后的 jog_release。 */
    QTRY_COMPARE(stub.requests.size(), 2);
    QCOMPARE(stub.requests.at(0).value(QStringLiteral("type")).toString(),
             QStringLiteral("jog_hold"));
    QCOMPARE(stub.requests.at(1).value(QStringLiteral("type")).toString(),
             QStringLiteral("jog_release"));
    QTRY_VERIFY(window.statusBar()->currentMessage().contains(QStringLiteral("320 ms")));
    const QString serverHint = window.statusBar()->currentMessage();
    qInfo() << "SERVER_REJECT_MESSAGE" << serverHint;
    QVERIFY2(serverHint.contains(QStringLiteral("E_JOG_INTERVAL")), qPrintable(serverHint));
    QVERIFY2(serverHint.contains(QStringLiteral("还需 320 ms")), qPrintable(serverHint));
    QTest::mouseRelease(aReverse, Qt::LeftButton);
    qInfo() << "ASSERT_SERVER_MESSAGE_VERBATIM PASS";
    window.close();
    QTest::qWait(100);
}

QTEST_MAIN(JogIntervalTest)
#include "test_jog_interval.moc"