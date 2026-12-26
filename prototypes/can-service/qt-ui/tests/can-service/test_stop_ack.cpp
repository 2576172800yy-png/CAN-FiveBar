#include <QtTest>
#include <QElapsedTimer>
#include <QTcpServer>
#include <QTcpSocket>
#include <QPointer>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include "../../servicejointcontroller.h"

/* b23-c01 / b24-c01：停止/急停应答的诚实语义与严格配对。
 * 全部使用本机 TCP 替身，不连板、不碰 CAN 硬件。本文件只证明界面层对
 * ok:true / ok:false(E_NOT_READY) / 无应答超时 / 迟到应答 四种情况的处理，
 * 不证明总线行为。b24-c01 新增后两例：迟到的 ok:true 不得被当成当前请求的
 * 确认，也不得清掉同类型的新请求。 */
class StopAckTest : public QObject {
    Q_OBJECT
private slots:
    void unconfirmedStopShowsBusMessage();
    void acknowledgedStopEmitsAccepted();
    void missingReplyReportsUnconfirmed();
    void estopIsHandledByType();
    void lateAckAfterTimeoutDoesNotAccept();
    void lateAckDoesNotClearNewPending();
    void stopStillSendsDuringActivePath();

private:
    struct StopPlan {
        QString mode;   // "ok" / "not_ready" / "silent"
        int delayMs;    // 应答延迟；0 表示立即回
    };
    struct Stub {
        QTcpServer server;
        QList<QJsonObject> requests;
        QByteArray buffer;
        /* 状态是否新鲜 / 心跳是否活跃：新增用例靠它们制造“就绪”与“掉线”，
         * 缺省保持 feedback_fresh=false，与原有用例的语义一致。 */
        bool feedbackFresh = false;
        bool heartbeatActive = true;
        /* b29-c06：position_path.active，用来验证“位置动作执行中停止仍可发”。 */
        bool pathActive = false;
        /* 每条 stop/estop 请求按顺序取一条计划；用完则按 silent 处理。 */
        QList<StopPlan> stopPlan;
        int stopIndex = 0;

        QJsonObject statusPayload() const
        {
            /* A 轴给齐 counts/angle_deg/mode/duty，status 分支才可能判 valid。 */
            QJsonObject axisA{{"counts", 1234}, {"angle_deg", 44.4},
                              {"mode", 1}, {"duty", 0}, {"fault", 0}};
            return QJsonObject{{"feedback_fresh", feedbackFresh},
                               {"heartbeat_active", heartbeatActive},
                               {"position_path", QJsonObject{{"active", pathActive},
                                                             {"result", QJsonValue::Null}}},
                               {"axes", QJsonObject{{"A", axisA}, {"B", QJsonObject()}}}};
        }

        static void write(QTcpSocket *peer, const QJsonObject &object)
        {
            if (!peer || peer->state() != QAbstractSocket::ConnectedState) return;
            peer->write(QJsonDocument(object).toJson(QJsonDocument::Compact) + '\n');
        }

        void start(const QString &reply = QStringLiteral("silent"), int delayMs = 0)
        {
            stopPlan = {StopPlan{reply, delayMs}};
            listen();
        }

        void listen()
        {
            QVERIFY(server.listen(QHostAddress::LocalHost, 0));
            qputenv("JOINT_SERVICE_URL",
                    QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
            QObject::connect(&server, &QTcpServer::newConnection, &server, [this]() {
                QTcpSocket *peer = server.nextPendingConnection();
                QObject::connect(peer, &QTcpSocket::readyRead, peer, [this, peer]() {
                    buffer += peer->readAll();
                    while (buffer.contains('\n')) {
                        const int at = buffer.indexOf('\n');
                        const QJsonObject req = QJsonDocument::fromJson(buffer.left(at)).object();
                        buffer.remove(0, at + 1);
                        const QString type = req.value("type").toString();
                        requests.append(req);
                        if (type == "stop" || type == "estop") {
                            const StopPlan plan = stopIndex < stopPlan.size()
                                ? stopPlan.at(stopIndex) : StopPlan{QStringLiteral("silent"), 0};
                            ++stopIndex;
                            if (plan.mode == QStringLiteral("silent")) continue;
                            QJsonObject reply{{"id", req.value("id")}, {"type", type}};
                            if (plan.mode == QStringLiteral("ok")) {
                                reply.insert("ok", true);
                                reply.insert("payload", QJsonObject{{"stopped", true}});
                            } else {
                                reply.insert("ok", false);
                                reply.insert("error", QJsonObject{{"code", "E_NOT_READY"},
                                                                  {"message", "停止未能送到总线"}});
                            }
                            if (plan.delayMs > 0) {
                                /* 迟到应答：用 QPointer 兜住连接已断的情况。 */
                                const QPointer<QTcpSocket> guard(peer);
                                QTimer::singleShot(plan.delayMs, peer, [guard, reply]() {
                                    if (!guard) return;
                                    write(guard.data(), reply);
                                });
                            } else {
                                write(peer, reply);
                            }
                            continue;
                        }
                        QJsonObject reply{{"id", req.value("id")}, {"type", type}, {"ok", true},
                                          {"payload", statusPayload()}};
                        write(peer, reply);
                    }
                });
            });
        }
    };
};

void StopAckTest::unconfirmedStopShowsBusMessage()
{
    Stub stub;
    stub.feedbackFresh = false;
    stub.start(QStringLiteral("not_ready"));
    ServiceJointController controller;
    QSignalSpy rejected(&controller, SIGNAL(stopRejected(QString,QString)));
    QSignalSpy accepted(&controller, SIGNAL(stopAccepted(QString)));
    controller.activate();
    QTRY_VERIFY(controller.isConnected());
    controller.stop();
    QTRY_VERIFY(!rejected.isEmpty());
    QCOMPARE(rejected.last().at(0).toString(), QStringLiteral("stop"));
    const QString reason = rejected.last().at(1).toString();
    qInfo().noquote() << "STOP_REJECT_REASON:" << reason;
    QVERIFY2(reason.startsWith(QStringLiteral("停止未能送到总线，请人工确认/断 12 V")),
             qPrintable(reason));
    QVERIFY2(!reason.contains(QStringLiteral("控制服务未就绪")), qPrintable(reason));
    QVERIFY(accepted.isEmpty());
    // 停止失败不得把控制器显示为可用。
    QVERIFY(!controller.isReady());
    controller.deactivate();
}

void StopAckTest::acknowledgedStopEmitsAccepted()
{
    Stub stub;
    stub.feedbackFresh = false;
    stub.start(QStringLiteral("ok"));
    ServiceJointController controller;
    QSignalSpy rejected(&controller, SIGNAL(stopRejected(QString,QString)));
    QSignalSpy accepted(&controller, SIGNAL(stopAccepted(QString)));
    controller.activate();
    QTRY_VERIFY(controller.isConnected());
    controller.stop();
    QTRY_VERIFY(!accepted.isEmpty());
    QCOMPARE(accepted.last().at(0).toString(), QStringLiteral("stop"));
    QVERIFY(rejected.isEmpty());
    controller.deactivate();
}

void StopAckTest::missingReplyReportsUnconfirmed()
{
    Stub stub;
    stub.feedbackFresh = false;
    stub.start(QStringLiteral("silent"));
    ServiceJointController controller;
    QSignalSpy rejected(&controller, SIGNAL(stopRejected(QString,QString)));
    QSignalSpy accepted(&controller, SIGNAL(stopAccepted(QString)));
    controller.activate();
    QTRY_VERIFY(controller.isConnected());
    controller.stop();
    // 看门狗 2 s（QTRY 默认等 5 s，足够），但绝不能报成功。
    QTRY_VERIFY(!rejected.isEmpty());
    const QString reason = rejected.last().at(1).toString();
    qInfo().noquote() << "STOP_UNCONFIRMED_REASON:" << reason;
    QVERIFY2(reason.contains(QStringLiteral("未确认")), qPrintable(reason));
    QVERIFY(accepted.isEmpty());
    QVERIFY(!controller.isReady());
    controller.deactivate();
}

void StopAckTest::estopIsHandledByType()
{
    Stub stub;
    stub.feedbackFresh = false;
    stub.start(QStringLiteral("ok"));
    ServiceJointController controller;
    QSignalSpy accepted(&controller, SIGNAL(stopAccepted(QString)));
    controller.activate();
    QTRY_VERIFY(controller.isConnected());
    controller.emergencyStop();
    QTRY_VERIFY(!accepted.isEmpty());
    QCOMPARE(accepted.last().at(0).toString(), QStringLiteral("estop"));
    bool sawEstop = false;
    for (const QJsonObject &request : stub.requests) {
        if (request.value("type").toString() != QStringLiteral("estop")) continue;
        sawEstop = true;
        // 报文形状与改动前一致：id/type/payload，payload 为空对象。
        // Qt5 没有 QJsonObject 的 QTest::toString，这里改成字段比较。
        const QJsonObject payload = request.value("payload").toObject();
        QVERIFY2(payload.isEmpty(),
                 qPrintable(QStringLiteral("estop payload 非空：")
                            + QJsonDocument(payload).toJson(QJsonDocument::Compact)));
        QVERIFY(request.value("id").isDouble());
        QCOMPARE(request.value("type").toString(), QStringLiteral("estop"));
    }
    QVERIFY(sawEstop);
    qInfo("ASSERT_STOP_ACK_BY_TYPE PASS");
    controller.deactivate();
}

/* b24-c01 用例一：2 s 看门狗先判“未确认”，2.6 s 才到的 ok:true 整条忽略。
 * 断言：只有 1 条 stopRejected（未确认）、stopAccepted 为空、锁定窗内不得
 * 提前就绪；锁定窗过后状态恢复才就绪。 */
void StopAckTest::lateAckAfterTimeoutDoesNotAccept()
{
    Stub stub;
    stub.feedbackFresh = true;
    stub.heartbeatActive = true;
    stub.start(QStringLiteral("ok"), 2600);
    ServiceJointController controller;
    QSignalSpy rejected(&controller, SIGNAL(stopRejected(QString,QString)));
    QSignalSpy accepted(&controller, SIGNAL(stopAccepted(QString)));
    controller.activate();
    QTRY_VERIFY(controller.isConnected());
    /* 先确认初始真的就绪，否则“未确认后不得提前解除”没有可判的对象。 */
    QTRY_VERIFY_WITH_TIMEOUT(controller.isReady(), 4000);
    QElapsedTimer clock;
    clock.start();
    controller.stop();
    QTRY_VERIFY_WITH_TIMEOUT(!rejected.isEmpty(), 6000);
    QVERIFY2(clock.elapsed() >= 1900,
             qPrintable(QStringLiteral("应答过早，未走到超时路径：%1 ms").arg(clock.elapsed())));
    QCOMPARE(rejected.count(), 1);
    QCOMPARE(rejected.last().at(0).toString(), QStringLiteral("stop"));
    QVERIFY2(rejected.last().at(1).toString().contains(QStringLiteral("未确认")),
             qPrintable(rejected.last().at(1).toString()));
    QVERIFY(accepted.isEmpty());
    QVERIFY(!controller.isReady());
    /* 迟到应答在 stop 后约 2.6 s 到达，此刻仍在锁定窗（超时后 2.5 s）内。 */
    QTest::qWait(800);
    QVERIFY2(accepted.isEmpty(), "迟到 ok:true 被当成确认（stopAccepted 非空）");
    QVERIFY2(rejected.count() == 1, "迟到 ok:true 又触发了一条 reject");
    QVERIFY2(!controller.isReady(), "迟到 ok:true 提前解除了停止未确认锁定");
    /* 锁定窗过后，status 仍新鲜 → 恢复就绪。 */
    QTRY_VERIFY_WITH_TIMEOUT(controller.isReady(), 6000);
    QVERIFY(accepted.isEmpty());
    QCOMPARE(rejected.count(), 1);
    qInfo("ASSERT_LATE_ACK_IGNORED PASS");
    controller.deactivate();
}

/* b24-c01 用例二：stop#1 超时未确认后立刻发 stop#2；stop#1 的迟到 ok:true
 * 在 stop#2 待确认期间到达。断言：stopAccepted 为空、两条都是“未确认”，
 * 且 stop#2 的 pending 没被 #1 的迟到应答清掉（否则只会有 1 条 reject）。 */
void StopAckTest::lateAckDoesNotClearNewPending()
{
    Stub stub;
    stub.feedbackFresh = true;
    stub.heartbeatActive = true;
    stub.stopPlan = {StopPlan{QStringLiteral("ok"), 2200},      // stop#1：迟到 2.2 s
                     StopPlan{QStringLiteral("silent"), 0}};    // stop#2：静默，等看门狗
    stub.listen();
    ServiceJointController controller;
    QSignalSpy rejected(&controller, SIGNAL(stopRejected(QString,QString)));
    QSignalSpy accepted(&controller, SIGNAL(stopAccepted(QString)));
    controller.activate();
    QTRY_VERIFY(controller.isConnected());
    QTRY_VERIFY_WITH_TIMEOUT(controller.isReady(), 4000);
    controller.stop();                                   // stop#1
    QTRY_VERIFY_WITH_TIMEOUT(rejected.count() >= 1, 6000);
    QCOMPARE(rejected.at(0).at(0).toString(), QStringLiteral("stop"));
    QVERIFY2(rejected.at(0).at(1).toString().contains(QStringLiteral("未确认")),
             qPrintable(rejected.at(0).at(1).toString()));
    /* 紧接着发 stop#2，赶在 stop#1 的迟到应答（约 2.2 s）之前。 */
    controller.stop();
    QTRY_VERIFY_WITH_TIMEOUT(rejected.count() >= 2, 6000);
    QVERIFY2(accepted.isEmpty(), "两条 stop 都不该产生 stopAccepted");
    QVERIFY2(rejected.at(1).at(1).toString().contains(QStringLiteral("未确认")),
             qPrintable(rejected.at(1).at(1).toString()));
    QCOMPARE(rejected.count(), 2);
    qInfo("ASSERT_LATE_ACK_KEEPS_NEW_PENDING PASS");
    controller.deactivate();
}

/* b29-c06 追加：position_path.active 期间，新的位置请求被本地拦下，但停止
 * 与急停永远可发，并且仍走原有的 id → 待确认表与应答语义。 */
void StopAckTest::stopStillSendsDuringActivePath()
{
    Stub stub;
    stub.feedbackFresh = true;
    stub.heartbeatActive = true;
    stub.pathActive = true;
    stub.start(QStringLiteral("ok"));
    ServiceJointController controller;
    QSignalSpy rejected(&controller, SIGNAL(motionRejected(QString)));
    QSignalSpy accepted(&controller, SIGNAL(stopAccepted(QString)));
    controller.activate();
    QTRY_VERIFY(controller.isConnected());
    QTRY_VERIFY_WITH_TIMEOUT(controller.isReady(), 4000);
    /* 有路径在跑：示例/角度/回默认必须被拒。 */
    QVERIFY(controller.requestShapePath(QStringLiteral("line"), QList<double>{3.0, 0.0},
                                        QStringLiteral("right")) < 0);
    QVERIFY(controller.requestMoveAngle(10.0, 5.0) < 0);
    QVERIFY(controller.requestMoveHome() < 0);
    QTRY_VERIFY(!rejected.isEmpty());
    QVERIFY2(rejected.last().at(0).toString().contains(QStringLiteral("执行中")),
             qPrintable(rejected.last().at(0).toString()));
    /* 停止不受影响：仍在待确认表里、仍能被 ok:true 确认。 */
    controller.stop();
    QTRY_VERIFY(!accepted.isEmpty());
    QCOMPARE(accepted.last().at(0).toString(), QStringLiteral("stop"));
    bool sawStop = false;
    for (const QJsonObject &request : stub.requests)
        if (request.value(QStringLiteral("type")).toString() == QStringLiteral("stop"))
            sawStop = true;
    QVERIFY(sawStop);
    qInfo("ASSERT_STOP_SENDS_DURING_ACTIVE_PATH PASS");
    controller.deactivate();
}

QTEST_GUILESS_MAIN(StopAckTest)
#include "test_stop_ack.moc"