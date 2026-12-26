#include <QtTest>
#include <QDir>
#include <functional>
#include <QElapsedTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QScopedPointer>
#include <QStatusBar>
#include <QTcpServer>
#include <QTcpSocket>
#include "../../mainwindow.h"
#include "../../servicejointcontroller.h"

/* b36-c06：休眠徽标与入口的界面层测试（本机 TCP 替身 + offscreen）。
 * 只证明界面行为与 JSON 形状：服务端状态机（b36-c05）不在本测试范围内，
 * 板端真机显示与真实休眠语义由卡片 §6 的截屏与 TCP 驱动证据承担。 */
class SleepUiTest : public QObject {
    Q_OBJECT
private slots:
    void badgeStartsUnknownThenFollowsSleepState();
    void sleepOkShowsAsleepAndGreysMotion();
    void sleepNoSemanticsReturnsOnlineWithReason();
    void sleepBusyKeepsOnlineAndReports();
    void asleepKeepsStopAvailable();
    void captureAsleepShot();

private:
    struct Stub {
        QTcpServer server;
        QList<QJsonObject> requests;
        QByteArray buffer;
        QString sleepState = QStringLiteral("ONLINE");
        QString sleepReply = QStringLiteral("ok");      /* ok | no_semantics | busy */
        QString wakeReply = QStringLiteral("ok");
        bool feedbackFresh = true;

        int count(const QString &type) const
        {
            int total = 0;
            for (const QJsonObject &request : requests)
                if (request.value(QStringLiteral("type")).toString() == type) ++total;
            return total;
        }

        QJsonObject statusPayload() const
        {
            QJsonObject a{{"counts", -103}, {"angle_deg", 118.74}, {"mode", 0}, {"duty", 0}, {"fault", 0}};
            QJsonObject b{{"counts", 480}, {"angle_deg", 59.48}, {"mode", 0}, {"duty", 0}, {"fault", 0}};
            return QJsonObject{{"feedback_fresh", feedbackFresh},
                               {"heartbeat_active", true},
                               {"axes", QJsonObject{{"A", a}, {"B", b}}},
                               {"pose", QJsonObject{{"link_deg", QJsonArray{118.74, 59.48}},
                                                    {"tip_cm", QJsonArray{0.0, 7.07}},
                                                    {"reachable", true}}},
                               {"position_path", QJsonObject{{"active", false}, {"result", QJsonValue()}}},
                               {"default_pose_deg", QJsonArray{120.0, 60.0}},
                               {"counts_per_rev", 3432}};
        }

        static QJsonObject errorReply(const QString &type, const QJsonValue &id,
                                      const QString &code, const QString &message)
        {
            return QJsonObject{{"id", id},
                               {"type", type},
                               {"ok", false},
                               {"error", QJsonObject{{"code", code}, {"message", message}}}};
        }

        void listen(QObject *owner)
        {
            QVERIFY(server.listen(QHostAddress::LocalHost, 0));
            qputenv("JOINT_SERVICE_URL",
                    QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
            QObject::connect(&server, &QTcpServer::newConnection, owner, [this]() {
                QTcpSocket *peer = server.nextPendingConnection();
                QObject::connect(peer, &QTcpSocket::readyRead, peer, [this, peer]() {
                    buffer += peer->readAll();
                    while (buffer.contains('\n')) {
                        const int at = buffer.indexOf('\n');
                        const QJsonObject request = QJsonDocument::fromJson(buffer.left(at)).object();
                        buffer.remove(0, at + 1);
                        requests.append(request);
                        const QString type = request.value(QStringLiteral("type")).toString();
                        const QJsonValue id = request.value(QStringLiteral("id"));
                        QJsonObject reply{{"id", id}, {"type", type}};
                        if (type == QStringLiteral("status")) {
                            reply.insert(QStringLiteral("ok"), true);
                            reply.insert(QStringLiteral("payload"), statusPayload());
                        } else if (type == QStringLiteral("sleep_state")) {
                            reply.insert(QStringLiteral("ok"), true);
                            reply.insert(QStringLiteral("payload"),
                                         QJsonObject{{"state", sleepState},
                                                     {"since", QStringLiteral("2021-07-25T19:26:17Z")},
                                                     {"since_epoch", 1627241177.0},
                                                     {"silence_ms", 90},
                                                     {"last_error", QJsonValue()}});
                        } else if (type == QStringLiteral("sleep")) {
                            if (sleepReply == QStringLiteral("ok")) {
                                reply.insert(QStringLiteral("ok"), true);
                                reply.insert(QStringLiteral("payload"),
                                             QJsonObject{{"state", QStringLiteral("slept")},
                                                         {"silence_ms", 320}});
                                /* 服务端真相：休眠成功后 sleep_state 就是 ASLEEP。
                                 * 替身必须同步，否则客户端随后的 sleep_state 复查会
                                 * 把徽标翻回在线（界面行为本身是对的）。 */
                                sleepState = QStringLiteral("ASLEEP");
                            } else if (sleepReply == QStringLiteral("no_semantics")) {
                                reply = errorReply(type, id, QStringLiteral("E_NO_SLEEP_SEMANTICS"),
                                                   QStringLiteral("1.5 s 内 0x201 未静默，从站没有睡眠语义"));
                                sleepState = QStringLiteral("ONLINE");
                            } else {
                                reply = errorReply(type, id, QStringLiteral("E_BUSY"),
                                                   QStringLiteral("motion_active"));
                            }
                        } else if (type == QStringLiteral("wake")) {
                            if (wakeReply == QStringLiteral("ok")) {
                                reply.insert(QStringLiteral("ok"), true);
                                reply.insert(QStringLiteral("payload"),
                                             QJsonObject{{"state", QStringLiteral("online")},
                                                         {"first_201_ms", 120}});
                                sleepState = QStringLiteral("ONLINE");
                            } else {
                                reply = errorReply(type, id, QStringLiteral("E_NOT_READY"),
                                                   QStringLiteral("wake_timeout"));
                            }
                        } else {
                            reply.insert(QStringLiteral("ok"), true);
                            reply.insert(QStringLiteral("payload"), QJsonObject());
                        }
                        if (peer->state() == QAbstractSocket::ConnectedState)
                            peer->write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n');
                    }
                });
            });
        }
    };

    struct Fixture {
        Stub stub;
        QScopedPointer<MainWindow> window;
        ServiceJointController *service = nullptr;
        QLabel *badge = nullptr;
        QPushButton *button = nullptr;
        QPushButton *aForward = nullptr;
        QPushButton *home = nullptr;
        QPushButton *emergency = nullptr;

        ~Fixture()
        {
            if (!window) return;
            window->close();
            QTest::qWait(150);
            window.reset();
            QTest::qWait(30);
        }
    };

    static void prepare(Fixture &fixture)
    {
        fixture.stub.listen(&fixture.stub.server);
        qputenv("JOINT_BACKEND", "can_service");
        qunsetenv("JOINT_UI_GEOMETRY");
        qunsetenv("S16_UI_METRICS");
        qunsetenv("S16_UI_SLEEP_STATE");
        fixture.window.reset(new MainWindow);
        fixture.window->resize(1024, 600);
        fixture.window->show();
        fixture.service = fixture.window->findChild<ServiceJointController *>();
        fixture.badge = fixture.window->findChild<QLabel *>(QStringLiteral("sleepBadge"));
        fixture.button = fixture.window->findChild<QPushButton *>(QStringLiteral("sleepButton"));
        fixture.aForward = fixture.window->findChild<QPushButton *>(QStringLiteral("aForwardButton"));
        fixture.home = fixture.window->findChild<QPushButton *>(QStringLiteral("homeButton"));
        fixture.emergency = fixture.window->findChild<QPushButton *>(QStringLiteral("emergencyButton"));
    }

    static bool waitFor(std::function<bool()> predicate, int totalMs = 8000)
    {
        QElapsedTimer timer;
        timer.start();
        while (timer.elapsed() < totalMs) {
            QTest::qWait(40);
            if (predicate()) return true;
        }
        return false;
    }

    static bool waitReady(Fixture &fixture, int totalMs = 8000)
    {
        return waitFor([&fixture]() { return fixture.service && fixture.service->isReady(); }, totalMs);
    }
};

void SleepUiTest::badgeStartsUnknownThenFollowsSleepState()
{
    Fixture fixture;
    prepare(fixture);
    QVERIFY(fixture.badge);
    QVERIFY(fixture.button);
    QVERIFY(waitFor([&fixture]() { return fixture.badge->text() == QStringLiteral("在线"); }));
    QCOMPARE(fixture.button->text(), QStringLiteral("休眠"));
    QVERIFY(fixture.button->isEnabled());
    QVERIFY(fixture.stub.count(QStringLiteral("sleep_state")) >= 1);
    /* 徽标颜色必须与状态一致，不能只有文字变了。 */
    QVERIFY(fixture.badge->styleSheet().contains(QStringLiteral("#0E6B60")));
}

void SleepUiTest::sleepOkShowsAsleepAndGreysMotion()
{
    Fixture fixture;
    prepare(fixture);
    QVERIFY(waitReady(fixture));
    QVERIFY(waitFor([&fixture]() { return fixture.button->text() == QStringLiteral("休眠"); }));
    QTest::mouseClick(fixture.button, Qt::LeftButton);
    QVERIFY(waitFor([&fixture]() { return fixture.badge->text() == QStringLiteral("已休眠"); }));
    QCOMPARE(fixture.stub.count(QStringLiteral("sleep")), 1);
    QCOMPARE(fixture.button->text(), QStringLiteral("唤醒"));
    /* ASLEEP 必须还能点：否则没有唤醒出口。 */
    QVERIFY(fixture.button->isEnabled());
    QVERIFY(!fixture.aForward->isEnabled());
    QVERIFY(!fixture.home->isEnabled());
    QVERIFY(fixture.emergency->isEnabled());
    QVERIFY(fixture.badge->styleSheet().contains(QStringLiteral("#24578C")));
    /* 横幅要说清“命令会被丢弃”。 */
    QLabel *notice = fixture.window->findChild<QLabel *>(QStringLiteral("modeNotice"));
    QVERIFY(notice);
    QVERIFY(notice->text().contains(QStringLiteral("运动命令会被丢弃")));
}

void SleepUiTest::sleepNoSemanticsReturnsOnlineWithReason()
{
    Fixture fixture;
    fixture.stub.sleepReply = QStringLiteral("no_semantics");
    prepare(fixture);
    QVERIFY(waitReady(fixture));
    QVERIFY(waitFor([&fixture]() { return fixture.button->text() == QStringLiteral("休眠"); }));
    QTest::mouseClick(fixture.button, Qt::LeftButton);
    /* 失败后必须回到「在线」，并把服务端的错误码原样说给操作员。 */
    QVERIFY(waitFor([&fixture]() { return fixture.badge->text() == QStringLiteral("在线"); }));
    QCOMPARE(fixture.button->text(), QStringLiteral("休眠"));
    QVERIFY(fixture.aForward->isEnabled());
    const QString message = fixture.window->statusBar()->currentMessage();
    QVERIFY2(message.contains(QStringLiteral("E_NO_SLEEP_SEMANTICS")), qPrintable(message));
}

void SleepUiTest::sleepBusyKeepsOnlineAndReports()
{
    Fixture fixture;
    fixture.stub.sleepReply = QStringLiteral("busy");
    prepare(fixture);
    QVERIFY(waitReady(fixture));
    QVERIFY(waitFor([&fixture]() { return fixture.button->text() == QStringLiteral("休眠"); }));
    QTest::mouseClick(fixture.button, Qt::LeftButton);
    QVERIFY(waitFor([&fixture]() { return fixture.badge->text() == QStringLiteral("在线"); }));
    const QString message = fixture.window->statusBar()->currentMessage();
    QVERIFY2(message.contains(QStringLiteral("E_BUSY")), qPrintable(message));
    QVERIFY(fixture.button->isEnabled());
}

void SleepUiTest::asleepKeepsStopAvailable()
{
    Fixture fixture;
    fixture.stub.sleepState = QStringLiteral("ASLEEP");
    prepare(fixture);
    QVERIFY(waitFor([&fixture]() { return fixture.badge->text() == QStringLiteral("已休眠"); }));
    QVERIFY(!fixture.aForward->isEnabled());
    QVERIFY(!fixture.home->isEnabled());
    /* 停止/急停不受休眠闸门影响（服务端也保证它们随时可用）。 */
    QVERIFY(fixture.emergency->isEnabled());
    QCOMPARE(fixture.button->text(), QStringLiteral("唤醒"));
}

void SleepUiTest::captureAsleepShot()
{
    const QString directory = qEnvironmentVariable("S16_SHOT_DIR");
    if (directory.isEmpty()) QSKIP("S16_SHOT_DIR 未设置，跳过截图");
    QDir().mkpath(directory);
    Fixture fixture;
    fixture.stub.sleepState = QStringLiteral("ASLEEP");
    prepare(fixture);
    QVERIFY(waitFor([&fixture]() { return fixture.badge->text() == QStringLiteral("已休眠"); }));
    QTest::qWait(400);
    const QPixmap shot = fixture.window->grab();
    QCOMPARE(shot.size(), QSize(1024, 600));
    QVERIFY(shot.save(directory + QStringLiteral("/offscreen-asleep.png")));
}

QTEST_MAIN(SleepUiTest)
#include "test_sleep_ui.moc"