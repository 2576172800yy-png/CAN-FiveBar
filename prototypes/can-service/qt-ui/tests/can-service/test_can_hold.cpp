#include <QtTest>
#include <QTcpServer>
#include <QTcpSocket>
#include <QElapsedTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMouseEvent>
#include <QPushButton>
#include <QComboBox>
#include <QStatusBar>
#include <QThread>
#include <QEvent>
#include <QRegularExpression>
#include "../../mainwindow.h"
#include "../../servicejointcontroller.h"

/* b38-c10：松手确定性（缺陷 B）两根探针共用的替身。额外的价值是「每个请求
 * 到达替身的时刻」——界面发得早不早、松手后停得及不及时，只看这个时刻。 */
static void serveHoldStub(QTcpServer &server, QObject *owner, QByteArray &buffer,
                          const QElapsedTimer &clock, QList<qint64> *holds,
                          QList<qint64> *releases)
{
    QObject::connect(&server, &QTcpServer::newConnection, owner,
                     [&server, &buffer, &clock, holds, releases]() {
        QTcpSocket *peer = server.nextPendingConnection();
        QObject::connect(peer, &QTcpSocket::readyRead, peer,
                         [peer, &buffer, &clock, holds, releases]() {
            buffer += peer->readAll();
            while (buffer.contains('\n')) {
                const int at = buffer.indexOf('\n');
                const QJsonObject req = QJsonDocument::fromJson(buffer.left(at)).object();
                buffer.remove(0, at + 1);
                const QString type = req.value("type").toString();
                if (type == "jog_hold" && holds) holds->append(clock.elapsed());
                if (type == "jog_release" && releases) releases->append(clock.elapsed());
                QJsonObject axis{{"counts", 0}, {"angle_deg", 0.0}, {"mode", 0},
                                 {"duty", 0}, {"fault", 0}};
                QJsonObject payload{{"feedback_fresh", true},
                                    {"heartbeat_active", true},
                                    {"axes", QJsonObject{{"A", axis}, {"B", axis}}}};
                QJsonObject reply{{"id", req.value("id")}, {"type", type}, {"ok", true},
                                  {"payload", payload}};
                peer->write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n');
            }
        });
    });
}

class HoldTest : public QObject {
    Q_OBJECT
private slots:
    void sequentialAxesAndLostRelease();
    /* b38-c10（缺陷 B）：松手丢失时由硬上限兜住；松手迟到时停止请求不被放大。 */
    void holdCapBoundsRunaway();
    void releaseDelayNotAmplified();
    /* b39-c02：双端时间戳打点（press_seen／hold_sent／released_seen／release_sent／
     * release_ack）必须真的输出、格式可解析、顺序正确。 */
    void timestampLinesEmitted();
    /* b39-c03（缺陷 B 的安全加固）：松手在任何情况下都不得被静默丢弃。 */
    void releaseQueuedWhileDisconnected();
    void writeFailureRetriedOnce();
    void connectedReleaseSequenceUnchanged();
};

void HoldTest::sequentialAxesAndLostRelease()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    QList<QJsonObject> requests;
    QByteArray buffer;
    connect(&server, &QTcpServer::newConnection, this, [&]() {
        QTcpSocket *peer = server.nextPendingConnection();
        connect(peer, &QTcpSocket::readyRead, this, [&, peer]() {
            buffer += peer->readAll();
            while (buffer.contains('\n')) {
                const int at = buffer.indexOf('\n');
                const QJsonObject req = QJsonDocument::fromJson(buffer.left(at)).object();
                buffer.remove(0, at + 1);
                const QString type = req.value("type").toString();
                if (type == "jog_hold" || type == "jog_release") requests.append(req);
                QJsonObject axis{{"counts", 0}, {"angle_deg", 0.0}, {"mode", 0}, {"duty", 0}, {"fault", 0}};
                QJsonObject payload{{"feedback_fresh", true}, {"axes", QJsonObject{{"A", axis}, {"B", axis}}}};
                QJsonObject reply{{"id", req.value("id")}, {"type", type}, {"ok", true}, {"payload", payload}};
                peer->write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n');
            }
        });
    });
    qputenv("JOINT_BACKEND", "can_service");
    /* b34-c02：界面在按下瞬间本地预判点动间隔（默认 1000 ms，S16_JOG_INTERVAL_MS 可覆盖）。
     * 本用例有「同一轴连着按两次」的序列，必须等过间隔；取环境变量下限 600 ms 以缩短等待，
     * 同时顺带验证界面确实按环境变量解析间隔。 */
    qputenv("S16_JOG_INTERVAL_MS", "600");
    qputenv("JOINT_UI_GEOMETRY", "1");
    qputenv("S16_UI_METRICS", "1");
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    /* b29-c06：1024x600 三栏改版后中栏姿态控件与右栏示例下拉必须存在。 */
    QVERIFY(window.findChild<QWidget *>(QStringLiteral("poseView")));
    QVERIFY(window.findChild<QComboBox *>(QStringLiteral("shapeCombo")));
    QPushButton *actual = nullptr;
    for (QPushButton *button : window.findChildren<QPushButton *>())
        if (button->text() == QStringLiteral("实际模式")) actual = button;
    QVERIFY(actual);
    QTest::mouseClick(actual, Qt::LeftButton);
    ServiceJointController *controller = window.findChild<ServiceJointController *>();
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    const QStringList names{"aForwardButton", "bForwardButton", "aReverseButton"};
    const QStringList axes{"A", "B", "A"};
    const QList<int> directions{1, 1, -1};
    /* b24-c01：CAN 界面的速度档默认是 25%（B 轴扭矩需要），A 轴在 bindHold()
     * 里封顶 15%。本测试原先期望 10%，那是默认档改成 25% 之前的旧值，而它
     * 一直只编未跑，所以这条期望从没被检验过。 */
    const QList<int> levels{15, 25, 15};
    for (int i = 0; i < names.size(); ++i) {
        /* b34-c02：第 3 次按的是 A 轴反向，距第 1 次 A 松开不足间隔，先等过 600 ms。 */
        if (i == 2) QTest::qWait(650);
        QPushButton *button = window.findChild<QPushButton *>(names.at(i));
        QVERIFY(button);
        QTest::mousePress(button, Qt::LeftButton);
        QTest::mouseRelease(button, Qt::LeftButton);
        QTRY_COMPARE(requests.size(), (i + 1) * 2);
        QCOMPARE(requests.at(i * 2).value("type").toString(), QStringLiteral("jog_hold"));
        const QJsonObject hold = requests.at(i * 2).value("payload").toObject();
        QCOMPARE(hold.value("axis").toString(), axes.at(i));
        QCOMPARE(hold.value("direction").toInt(), directions.at(i));
        QCOMPARE(hold.value("level").toInt(), levels.at(i));
        QCOMPARE(requests.at(i * 2 + 1).value("type").toString(), QStringLiteral("jog_release"));
        QCOMPARE(requests.at(i * 2 + 1).value("payload").toObject().value("axis").toString(), axes.at(i));
    }
    qInfo("ASSERT_HOLD_RELEASE_A_B_A PASS");
    QPushButton *a = window.findChild<QPushButton *>(names.first());
    /* b34-c02：又要按 A 轴，距上一次 A 松开不足间隔。 */
    QTest::qWait(650);
    QTest::mousePress(a, Qt::LeftButton);
    QTRY_COMPARE(requests.size(), 7);
    QEvent deactivate(QEvent::WindowDeactivate);
    QCoreApplication::sendEvent(&window, &deactivate);
    QTRY_COMPARE(requests.size(), 8);
    QCOMPARE(requests.last().value("type").toString(), QStringLiteral("jog_release"));
    QPushButton *b = window.findChild<QPushButton *>(names.at(1));
    QTest::mousePress(b, Qt::LeftButton);
    QTest::mouseRelease(b, Qt::LeftButton);
    QTRY_COMPARE(requests.size(), 10);
    QCOMPARE(requests.at(8).value("payload").toObject().value("axis").toString(), QStringLiteral("B"));
    qInfo("ASSERT_LOST_RELEASE_RECOVERY PASS");
    QTest::qWait(5200);
    const QString screenshot = qEnvironmentVariable("S16_SCREENSHOT_PATH");
    if (!screenshot.isEmpty()) {
        QVERIFY(window.grab().save(screenshot + QStringLiteral("-1.png")));
        QTest::qWait(1100);
        QVERIFY(window.grab().save(screenshot + QStringLiteral("-2.png")));
    }
    window.close();
    QTest::qWait(100);
}
/* b38-c10（缺陷 B·方案一）：松手事件被吞掉时，界面靠「按住硬上限」兜底。
 * c08 实测名义 300 ms 按压通电 859 ms、位移越界 2.16×，根因不是服务端租期，而是
 * 界面事件链在负载下把 release 拖走甚至丢掉——这种情况下只有界面自己的绝对
 * 上限能保证「一定会停」。这里把上限压到 900 ms（S16_HOLD_CAP_MS）只按不松。 */
void HoldTest::holdCapBoundsRunaway()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    QByteArray buffer;
    QElapsedTimer clock;
    QList<qint64> holds, releases;
    serveHoldStub(server, this, buffer, clock, &holds, &releases);
    qputenv("JOINT_BACKEND", "can_service");
    qputenv("S16_JOG_INTERVAL_MS", "600");
    qputenv("S16_HOLD_CAP_MS", "900");
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    QPushButton *actual = nullptr;
    for (QPushButton *button : window.findChildren<QPushButton *>())
        if (button->text() == QStringLiteral("实际模式")) actual = button;
    QVERIFY(actual);
    QTest::mouseClick(actual, Qt::LeftButton);
    ServiceJointController *controller = window.findChild<ServiceJointController *>();
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *a = window.findChild<QPushButton *>(QStringLiteral("aForwardButton"));
    QVERIFY(a);
    clock.start();
    QTest::mousePress(a, Qt::LeftButton);   // 只按不松：模拟 release 丢失
    QTRY_VERIFY_WITH_TIMEOUT(releases.size() >= 1, 5000);
    const qint64 releaseAt = releases.first();
    qInfo("ASSERT_HOLD_CAP release_at_ms=%lld holds=%d", static_cast<long long>(releaseAt), holds.size());
    QVERIFY2(releaseAt >= 700, "硬上限提前松开（正常按住应不受影响）");
    QVERIFY2(releaseAt <= 1800, "松手丢失后没有被硬上限兜住，续期一直跑");
    QVERIFY2(holds.size() >= 2, "上限生效前应有续期");
    /* 提示必须说清是「上限」而不是「续期失败」：操作员要知道要不要重按。 */
    QVERIFY2(window.statusBar()->currentMessage().contains(QStringLiteral("上限")),
             "硬上限触发后状态栏没有说明上限");
    /* b38-c10：离屏截图（设 S16_SHOT_DIR 才写）——上限提示是操作员现场会看到的原话。 */
    const QString shotDir = qEnvironmentVariable("S16_SHOT_DIR");
    if (!shotDir.isEmpty()) {
        QTest::qWait(120);
        QVERIFY2(window.grab().save(shotDir + QStringLiteral("/b38c10-hold-cap.png")),
                 "硬上限提示截图写盘失败");
    }
    /* 之后用户真的松手：hold 已经结束，不能再补发一条 release。 */
    const int releasesBefore = releases.size();
    QTest::mouseRelease(a, Qt::LeftButton);
    QTest::qWait(400);
    QCOMPARE(releases.size(), releasesBefore);
    window.close();
    QTest::qWait(100);
}

/* b38-c10（缺陷 B）：把松手事件人为延后 T ms——精确地说是「松手已经发生，但
 * 事件循环被卡住 T ms 才轮到它」。用 postEvent + QThread::msleep 复现这个形态：
 * 队列里的 release 和界面定时器一起停摆，正是 c08 重载下 1.15–1.86 s 首帧延迟
 * 的同一种病。三档 T=300/600/900，看两件事：
 *   1) 停止请求到达服务端的时刻 ≈ T（界面自己没有再加一层延迟）；
 *   2) 不超过硬上限（上限在 loop 恢复后仍然有效，兜住更长的卡顿）。 */
void HoldTest::releaseDelayNotAmplified()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    QByteArray buffer;
    QElapsedTimer clock;
    QList<qint64> holds, releases;
    serveHoldStub(server, this, buffer, clock, &holds, &releases);
    qputenv("JOINT_BACKEND", "can_service");
    qputenv("S16_JOG_INTERVAL_MS", "600");
    qputenv("S16_HOLD_CAP_MS", "3000");
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    QPushButton *actual = nullptr;
    for (QPushButton *button : window.findChildren<QPushButton *>())
        if (button->text() == QStringLiteral("实际模式")) actual = button;
    QVERIFY(actual);
    QTest::mouseClick(actual, Qt::LeftButton);
    ServiceJointController *controller = window.findChild<ServiceJointController *>();
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *b = window.findChild<QPushButton *>(QStringLiteral("bForwardButton"));
    QVERIFY(b);
    for (int delayMs : {300, 600, 900}) {
        QTest::qWait(650);   // 同轴点动间隔（S16_JOG_INTERVAL_MS=600）
        const int releaseMark = releases.size();
        clock.restart();
        QTest::mousePress(b, Qt::LeftButton);
        /* 松手事件已经产生，但界面线程被卡住：事件在队列里等，定时器也不转。 */
        QMouseEvent *up = new QMouseEvent(QEvent::MouseButtonRelease,
                                          QPointF(b->width() / 2.0, b->height() / 2.0),
                                          Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
        QCoreApplication::postEvent(b, up);
        QThread::msleep(delayMs);
        QTRY_VERIFY_WITH_TIMEOUT(releases.size() > releaseMark, 4000);
        const qint64 releaseAt = releases.at(releaseMark);
        const int holdsThisRound = holds.size();
        qInfo("ASSERT_RELEASE_DELAY T=%d release_at_ms=%lld over=%lld holds=%d",
              delayMs, static_cast<long long>(releaseAt),
              static_cast<long long>(releaseAt - delayMs), holdsThisRound);
        /* 1) 界面从「事件循环恢复」到「停下」只多一个事件循环回合（<200 ms；
         *    板端实测同形态下是 0.5–1.3 s 的放大，这里必须看不到）。 */
        QVERIFY2(releaseAt <= delayMs + 200,
                 "界面在松手之后又加了延迟，停止请求被放大");
        /* 2) 再看一层保护：任何 T 都不得越过硬上限。 */
        QVERIFY2(releaseAt <= 3000, "停止请求越过硬上限");
        /* 3) 松手之后再没有续期帧。 */
        QTest::qWait(450);
        QCOMPARE(holds.size(), holdsThisRound);
    }
    window.close();
    QTest::qWait(100);
}

/* b39-c02：双端时间戳打点必须真的落盘。板端归因靠的是 `TS <epoch_ms> <tag> k=v...`
 * 这套固定格式——两端在同一块板上，CLOCK_REALTIME 同源，UI 的 TS 行可以直接和板端
 * `strace -tt` 的墙钟对表。这里用消息处理器截获 qInfo 输出，验证「按下→续期→松手→
 * 服务应答」这条链上五类打点都在、格式可解析、顺序与时刻都自洽。 */
static QStringList g_tsLines;

static void captureTsLines(QtMsgType, const QMessageLogContext &, const QString &message)
{
    if (message.startsWith(QStringLiteral("TS "))) g_tsLines.append(message);
}

void HoldTest::timestampLinesEmitted()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    QByteArray buffer;
    QElapsedTimer clock;
    QList<qint64> holds, releases;
    serveHoldStub(server, this, buffer, clock, &holds, &releases);
    qputenv("JOINT_BACKEND", "can_service");
    qputenv("S16_JOG_INTERVAL_MS", "600");
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    QPushButton *actual = nullptr;
    for (QPushButton *button : window.findChildren<QPushButton *>())
        if (button->text() == QStringLiteral("实际模式")) actual = button;
    QVERIFY(actual);
    QTest::mouseClick(actual, Qt::LeftButton);
    ServiceJointController *controller = window.findChild<ServiceJointController *>();
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *a = window.findChild<QPushButton *>(QStringLiteral("aForwardButton"));
    QVERIFY(a);

    g_tsLines.clear();
    QtMessageHandler previousHandler = qInstallMessageHandler(captureTsLines);
    QTest::mousePress(a, Qt::LeftButton);
    QTest::qWait(120);
    QTest::mouseRelease(a, Qt::LeftButton);
    QTRY_VERIFY_WITH_TIMEOUT(!g_tsLines.filter(QStringLiteral("release_ack")).isEmpty(), 3000);
    qInstallMessageHandler(previousHandler);

    const QRegularExpression linePattern(QStringLiteral("^TS (\\d{13}) ([a-z_]+)( .*)?$"));
    for (const QString &line : g_tsLines)
        QVERIFY2(linePattern.match(line).hasMatch(), qPrintable(line));
    auto indexOfTag = [](const QString &tag) {
        for (int i = 0; i < g_tsLines.size(); ++i) {
            const QString &line = g_tsLines.at(i);
            if (line.contains(QLatin1Char(' ') + tag + QLatin1Char(' '))
                || line.endsWith(QLatin1Char(' ') + tag))
                return i;
        }
        return -1;
    };
    const int pressAt = indexOfTag(QStringLiteral("press_seen"));
    const int holdAt = indexOfTag(QStringLiteral("hold_sent"));
    const int seenAt = indexOfTag(QStringLiteral("released_seen"));
    const int sentAt = indexOfTag(QStringLiteral("release_sent"));
    const int ackAt = indexOfTag(QStringLiteral("release_ack"));
    QVERIFY2(pressAt >= 0, "缺 TS press_seen");
    QVERIFY2(holdAt > pressAt, "hold_sent 必须晚于 press_seen");
    QVERIFY2(seenAt > holdAt, "released_seen 必须晚于 hold_sent");
    QVERIFY2(sentAt >= seenAt, "release_sent 必须不早于 released_seen");
    QVERIFY2(ackAt > sentAt, "release_ack 必须晚于 release_sent");
    QVERIFY2(g_tsLines.at(pressAt).contains(QStringLiteral("axis=A")), "press_seen 缺 axis=");
    QVERIFY2(g_tsLines.at(holdAt).contains(QStringLiteral("id=")), "hold_sent 缺 id=");
    QVERIFY2(g_tsLines.at(sentAt).contains(QStringLiteral("bytes=")), "release_sent 缺 bytes=");
    /* 时刻必须单调不减：对表靠的是同一块板的墙钟，出现倒序就说明取的不是它。 */
    qint64 lastStamp = 0;
    for (const QString &line : g_tsLines) {
        const qint64 stamp = linePattern.match(line).captured(1).toLongLong();
        QVERIFY2(stamp >= lastStamp, "TS 时刻出现倒序");
        lastStamp = stamp;
    }
    qInfo("ASSERT_TS_LINES lines=%d press=%d hold=%d released=%d sent=%d ack=%d",
          int(g_tsLines.size()), pressAt, holdAt, seenAt, sentAt, ackAt);
    window.close();
    QTest::qWait(100);
}

/* ==================== b39-c03：松手不得被静默丢弃 ====================
 * 缺陷（b38-c10 追到的最小点）：`jogRelease()` 在 `!isConnected()` 时直接 return，
 * 写失败也不管；断线那一下松手就彻底消失，只剩服务端 1000 ms 租期兜底。
 * 下面三根探针分别盯：断连排队＋重连补发、写失败重试一次、正常路径命令序列不变。 */

static bool tsHasTag(const QString &tag)
{
    for (const QString &line : g_tsLines)
        if (line.contains(QLatin1Char(' ') + tag + QLatin1Char(' '))
            || line.endsWith(QLatin1Char(' ') + tag))
            return true;
    return false;
}

static int countType(const QList<QJsonObject> &requests, const QString &type)
{
    int n = 0;
    for (const QJsonObject &r : requests)
        if (r.value(QStringLiteral("type")).toString() == type) ++n;
    return n;
}

static ServiceJointController *enterRealMode(MainWindow &window)
{
    QPushButton *actual = nullptr;
    for (QPushButton *button : window.findChildren<QPushButton *>())
        if (button->text() == QStringLiteral("实际模式")) actual = button;
    if (!actual) return nullptr;
    QTest::mouseClick(actual, Qt::LeftButton);
    return window.findChild<ServiceJointController *>();
}

/* 替身：replyReady 决定是否回「就绪」；dropOnHold 表示第一条 jog_hold 到达就砍连接。 */
static void serveReleaseStub(QTcpServer &server, QObject *owner, QByteArray &buffer,
                             QList<QJsonObject> *requests, bool *dropOnHold)
{
    QObject::connect(&server, &QTcpServer::newConnection, owner, [&server, &buffer, requests, dropOnHold]() {
        QTcpSocket *peer = server.nextPendingConnection();
        buffer.clear();
        QObject::connect(peer, &QTcpSocket::readyRead, peer, [peer, &buffer, requests, dropOnHold]() {
            buffer += peer->readAll();
            while (buffer.contains('\n')) {
                const int at = buffer.indexOf('\n');
                const QJsonObject req = QJsonDocument::fromJson(buffer.left(at)).object();
                buffer.remove(0, at + 1);
                const QString type = req.value("type").toString();
                if (requests) requests->append(req);
                if (type == "jog_hold" && dropOnHold && *dropOnHold) {
                    *dropOnHold = false;
                    peer->abort();   /* 服务侧断连：不回应、直接断 */
                    continue;
                }
                QJsonObject axis{{"counts", 0}, {"angle_deg", 0.0}, {"mode", 0},
                                 {"duty", 0}, {"fault", 0}};
                QJsonObject payload{{"feedback_fresh", true}, {"heartbeat_active", true},
                                    {"axes", QJsonObject{{"A", axis}, {"B", axis}}}};
                QJsonObject reply{{"id", req.value("id")}, {"type", type}, {"ok", true},
                                  {"payload", payload}};
                peer->write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n');
            }
        });
    });
}

void HoldTest::releaseQueuedWhileDisconnected()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    qputenv("JOINT_BACKEND", "can_service");
    qputenv("S16_JOG_INTERVAL_MS", "600");
    QByteArray buffer;
    QList<QJsonObject> requests;
    bool dropOnHold = true;
    serveReleaseStub(server, this, buffer, &requests, &dropOnHold);

    MainWindow window;
    window.resize(1024, 600);
    window.show();
    ServiceJointController *controller = enterRealMode(window);
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *a = window.findChild<QPushButton *>(QStringLiteral("aForwardButton"));
    QVERIFY(a);

    g_tsLines.clear();
    QtMessageHandler previous = qInstallMessageHandler(captureTsLines);
    QTest::mousePress(a, Qt::LeftButton);
    QTRY_VERIFY_WITH_TIMEOUT(!requests.isEmpty(), 3000);
    QTRY_VERIFY_WITH_TIMEOUT(!controller->isConnected(), 2000);
    QTest::mouseRelease(a, Qt::LeftButton);
    /* 关键断言：断连时松手必须进待发集合，而不是静默消失。 */
    QTRY_VERIFY_WITH_TIMEOUT(tsHasTag(QStringLiteral("release_queued")), 2000);
    /* 重连后必须立刻补发，替身要真的收到 jog_release。 */
    QTRY_VERIFY_WITH_TIMEOUT(countType(requests, QStringLiteral("jog_release")) >= 1, 8000);
    qInstallMessageHandler(previous);
    const int resendLines = int(g_tsLines.filter(QStringLiteral("release_resend")).size());
    QVERIFY2(resendLines >= 1, "重连后没有补发日志");
    qInfo("ASSERT_RELEASE_QUEUE queued=1 resend_lines=%d total_requests=%d",
          resendLines, int(requests.size()));
    window.close();
    QTest::qWait(100);
}

void HoldTest::writeFailureRetriedOnce()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    qputenv("JOINT_BACKEND", "can_service");
    qputenv("S16_JOG_INTERVAL_MS", "600");
    QByteArray buffer;
    QList<QJsonObject> requests;
    serveReleaseStub(server, this, buffer, &requests, nullptr);

    MainWindow window;
    window.resize(1024, 600);
    window.show();
    ServiceJointController *controller = enterRealMode(window);
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *a = window.findChild<QPushButton *>(QStringLiteral("aForwardButton"));
    QVERIFY(a);

    g_tsLines.clear();
    QtMessageHandler previous = qInstallMessageHandler(captureTsLines);
    QTest::mousePress(a, Qt::LeftButton);
    QTest::qWait(120);
    qputenv("JOINT_TEST_WRITE_FAIL", "1");   /* 让下一条 release 的首次 write() 返回 -1 */
    QTest::mouseRelease(a, Qt::LeftButton);
    QTRY_VERIFY_WITH_TIMEOUT(tsHasTag(QStringLiteral("release_ack")), 4000);
    qunsetenv("JOINT_TEST_WRITE_FAIL");
    qInstallMessageHandler(previous);
    /* 重试成功＝替身只看到一条 release（不是零条、也不是两条重复）。 */
    const int releases = countType(requests, QStringLiteral("jog_release"));
    qInfo("ASSERT_RELEASE_RETRY retried=%d releases_at_stub=%d",
          int(g_tsLines.filter(QStringLiteral("release_retry")).size()), releases);
    QVERIFY2(tsHasTag(QStringLiteral("release_retry_ok")), "写失败没有留下重试日志");
    QCOMPARE(releases, 1);
    window.close();
    QTest::qWait(100);
}

void HoldTest::connectedReleaseSequenceUnchanged()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    qputenv("JOINT_BACKEND", "can_service");
    qputenv("S16_JOG_INTERVAL_MS", "600");
    QByteArray buffer;
    QList<QJsonObject> requests;
    serveReleaseStub(server, this, buffer, &requests, nullptr);

    MainWindow window;
    window.resize(1024, 600);
    window.show();
    ServiceJointController *controller = enterRealMode(window);
    QVERIFY(controller);
    QTRY_VERIFY(controller->isReady());
    QPushButton *a = window.findChild<QPushButton *>(QStringLiteral("aForwardButton"));
    QVERIFY(a);

    QTest::mousePress(a, Qt::LeftButton);
    QTest::qWait(120);
    QTest::mouseRelease(a, Qt::LeftButton);
    QTRY_VERIFY_WITH_TIMEOUT(countType(requests, QStringLiteral("jog_release")) >= 1, 4000);
    /* 正常路径只许「一条 hold + 一条 release」，且字段与修前逐字节一致。 */
    QList<QJsonObject> motion;
    for (const QJsonObject &r : requests) {
        const QString t = r.value("type").toString();
        if (t == QStringLiteral("jog_hold") || t == QStringLiteral("jog_release")) motion.append(r);
    }
    QCOMPARE(motion.size(), 2);
    QCOMPARE(motion.at(0).value("type").toString(), QString("jog_hold"));
    QCOMPARE(motion.at(1).value("type").toString(), QString("jog_release"));
    QStringList holdKeys = motion.at(0).keys();
    holdKeys.sort();
    QCOMPARE(holdKeys, (QStringList{"id", "payload", "type"}));
    QStringList holdPayload = motion.at(0).value("payload").toObject().keys();
    holdPayload.sort();
    QCOMPARE(holdPayload, (QStringList{"axis", "direction", "level"}));
    QStringList relPayload = motion.at(1).value("payload").toObject().keys();
    relPayload.sort();
    QCOMPARE(relPayload, (QStringList{"axis"}));
    qInfo("ASSERT_RELEASE_SEQUENCE motion=%d hold_keys=%d release_payload_keys=%d",
          int(motion.size()), int(holdKeys.size()), int(relPayload.size()));
    window.close();
    QTest::qWait(100);
}

QTEST_MAIN(HoldTest)
#include "test_can_hold.moc"
