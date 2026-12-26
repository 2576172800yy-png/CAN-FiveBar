#include <QtTest>
#include <QTcpServer>
#include <QTcpSocket>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include "../../servicejointcontroller.h"

/* b24-c01 / b29-c06：CAN 服务客户端的协议形状与安全语义。
 * 两个用例都用本机 TCP 替身，不连板、不碰 CAN。第二个用例是本卡新增：
 * home / move_angle / shape_path 三个位置入口的 JSON 形状、回包配对、
 * 失败码不翻转就绪位，以及 position_path.active 期间的新请求门禁。 */
class ServiceTest : public QObject {
    Q_OBJECT
private slots:
    void statusAndSafety();
    void positionEntryRequests();
};

void ServiceTest::statusAndSafety()
{
    QTcpServer server;
    QVERIFY(server.listen(QHostAddress::LocalHost, 0));
    qputenv("JOINT_SERVICE_URL", QByteArray("tcp://127.0.0.1:") + QByteArray::number(server.serverPort()));
    bool fresh = true;
    QList<QJsonObject> received;
    QByteArray input;
    connect(&server, &QTcpServer::newConnection, this, [&]() {
        QTcpSocket *peer = server.nextPendingConnection();
        connect(peer, &QTcpSocket::readyRead, this, [&, peer]() {
            input += peer->readAll();
            while (input.contains('\n')) {
                int at = input.indexOf('\n');
                QJsonObject request = QJsonDocument::fromJson(input.left(at)).object();
                input.remove(0, at + 1);
                received.append(request);
                QJsonObject payload;
                if (request.value("type").toString() == "status") {
                    QJsonObject a{{"counts", 123}, {"angle_deg", 12.9}, {"mode", 0}, {"duty", 0}, {"fault", 8}};
                    QJsonObject b{{"counts", 456}, {"angle_deg", 47.8}, {"mode", 0}, {"duty", 0}, {"fault", 8}};
                    payload = QJsonObject{{"feedback_fresh", fresh}, {"feedback_age_ms", 12}, {"heartbeat_active", true}, {"axes", QJsonObject{{"A", a}, {"B", b}}}};
                } else payload = QJsonObject{{"stopped", true}};
                QJsonObject reply{{"id", request.value("id")}, {"type", request.value("type")}, {"ok", true}, {"payload", payload}};
                peer->write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n');
            }
        });
    });
    ServiceJointController controller;
    QSignalSpy feedback(&controller, SIGNAL(feedbackUpdated(JointFeedback)));
    QSignalSpy readiness(&controller, SIGNAL(readinessChanged(bool,QString)));
    controller.activate();
    QTRY_VERIFY(controller.isReady());
    QVERIFY(!feedback.isEmpty());
    JointFeedback result = qvariant_cast<JointFeedback>(feedback.last().at(0));
    QCOMPARE(result.positionCounts, 358); // 12.9 degrees mapped to the UI's 10000 counts/rev.
    QCOMPARE(result.backendLabel, QStringLiteral("CAN 服务 · A轴（等角换算）"));
    fresh = false;
    QTRY_VERIFY(!controller.isReady());
    QVERIFY(!readiness.isEmpty());
    QVERIFY(!readiness.last().at(1).toString().isEmpty());
    controller.start(500);
    controller.resetFault();
    controller.stop();
    QTRY_VERIFY([&received]() { for (const auto &r : received) if (r.value("type").toString() == "stop") return true; return false; }());
    bool stopped = false;
    for (const QJsonObject &request : received) {
        const QString type = request.value("type").toString();
        QVERIFY(type != "speed" && type != "position" && type != "atomic-position" && type != "zero" && type != "confirm");
        if (type == "stop") {
            QCOMPARE(request.value("payload").toObject(), QJsonObject());
            qInfo().noquote() << "STOP_JSON:" << QJsonDocument(request).toJson(QJsonDocument::Compact);
            stopped = true;
        }
    }
    QVERIFY(stopped);
    qInfo() << "ASSERT_NO_MOTION_REQUESTS PASS";
    qInfo() << "ASSERT_START_REJECTS_WITHOUT_REQUEST PASS";
    controller.deactivate();
}

namespace {

/* 位置入口用例的替身：status 带 pose / position_path / default_pose_deg /
 * counts_per_rev，三个位置请求回 ok:true + groups；failNext 指定下一次位置
 * 请求回的错误码。 */
struct EntryStub {
    QTcpServer server;
    QList<QJsonObject> received;
    QByteArray buffer;
    bool pathActive = false;
    QString failNext;
    int groups = 3;

    QJsonObject statusPayload() const
    {
        QJsonObject a{{"counts", -543}, {"angle_deg", 56.96}, {"mode", 2}, {"duty", 0}, {"fault", 0}};
        QJsonObject b{{"counts", -308}, {"angle_deg", -32.31}, {"mode", 2}, {"duty", 0}, {"fault", 0}};
        return QJsonObject{{"feedback_fresh", true},
                           {"heartbeat_active", true},
                           {"axes", QJsonObject{{"A", a}, {"B", b}}},
                           {"pose", QJsonObject{{"link_deg", QJsonArray{56.96, -32.31}},
                                                {"tip_cm", QJsonArray{0.9395, 3.4324}},
                                                {"reachable", true}}},
                           {"position_path", QJsonObject{{"active", pathActive},
                                                         {"result", pathActive ? QJsonValue::Null
                                                                               : QJsonValue(QStringLiteral("reached"))}}},
                           {"default_pose_deg", QJsonArray{56.96, -32.31}},
                           {"counts_per_rev", 3432}};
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
                    received.append(request);
                    const QString type = request.value("type").toString();
                    QJsonObject reply{{"id", request.value("id")}, {"type", type}};
                    if (type == "status") {
                        reply.insert("ok", true);
                        reply.insert("payload", statusPayload());
                    } else if (type == "home" || type == "move_angle" || type == "shape_path") {
                        if (!failNext.isEmpty()) {
                            reply.insert("ok", false);
                            reply.insert("error", QJsonObject{{"code", failNext},
                                                              {"message", "替身注入的拒绝"}});
                            failNext.clear();
                        } else {
                            reply.insert("ok", true);
                            reply.insert("payload", QJsonObject{{"accepted", true}, {"groups", groups}});
                        }
                    } else {
                        reply.insert("ok", true);
                        reply.insert("payload", QJsonObject{{"stopped", true}});
                    }
                    if (peer->state() == QAbstractSocket::ConnectedState)
                        peer->write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n');
                }
            });
        });
    }
};

} // namespace

void ServiceTest::positionEntryRequests()
{
    EntryStub stub;
    stub.listen(this);
    ServiceJointController controller;
    QSignalSpy accepted(&controller, SIGNAL(motionAccepted(QString,int)));
    QSignalSpy rejected(&controller, SIGNAL(motionRejected(QString)));
    QSignalSpy poses(&controller, SIGNAL(poseUpdated(QJsonObject)));
    QSignalSpy paths(&controller, SIGNAL(positionPathUpdated(bool,QString)));
    QSignalSpy defaults(&controller, SIGNAL(defaultPoseUpdated(double,double)));
    controller.activate();
    QTRY_VERIFY(controller.isReady());
    QTRY_VERIFY(!poses.isEmpty());
    QVERIFY(poses.last().at(0).toJsonObject().value(QStringLiteral("link_deg")).isArray());
    QTRY_VERIFY(!paths.isEmpty());
    QTRY_VERIFY(!defaults.isEmpty());
    QCOMPARE(controller.countsPerRev(), 3432);

    /* 3 cm 短直线：shape=line, size_cm=[3,0], direction=right。 */
    const qint64 id = controller.requestShapePath(QStringLiteral("line"), QList<double>{3.0, 0.0},
                                                  QStringLiteral("right"));
    QVERIFY(id > 0);
    QTRY_VERIFY([&stub]() { for (const auto &r : stub.received) if (r.value("type").toString() == "shape_path") return true; return false; }());
    QJsonObject shapeRequest;
    for (const QJsonObject &request : stub.received)
        if (request.value(QStringLiteral("type")).toString() == QStringLiteral("shape_path"))
            shapeRequest = request;
    QCOMPARE(shapeRequest.value(QStringLiteral("id")).toDouble(), static_cast<double>(id));
    const QJsonObject shapePayload = shapeRequest.value(QStringLiteral("payload")).toObject();
    QCOMPARE(shapePayload.value(QStringLiteral("shape")).toString(), QStringLiteral("line"));
    QCOMPARE(shapePayload.value(QStringLiteral("direction")).toString(), QStringLiteral("right"));
    QCOMPARE(shapePayload.value(QStringLiteral("size_cm")).toArray(),
             QJsonArray({3.0, 0.0}));
    qInfo().noquote() << "SHAPE_JSON:" << QJsonDocument(shapeRequest).toJson(QJsonDocument::Compact);
    QTRY_VERIFY(!accepted.isEmpty());
    QCOMPARE(accepted.last().at(0).toString(), QStringLiteral("shape_path"));
    QCOMPARE(accepted.last().at(1).toInt(), 3);

    /* 矩形：shape=rect, size_cm=[2.5,1.5]。 */
    controller.requestShapePath(QStringLiteral("rect"), QList<double>{2.5, 1.5},
                                QStringLiteral("right"));
    QTRY_VERIFY(accepted.count() >= 2);
    QJsonObject rectRequest;
    for (const QJsonObject &request : stub.received)
        if (request.value(QStringLiteral("payload")).toObject().value(QStringLiteral("shape")).toString()
            == QStringLiteral("rect"))
            rectRequest = request;
    const QJsonObject rectPayload = rectRequest.value(QStringLiteral("payload")).toObject();
    QCOMPARE(rectPayload.value(QStringLiteral("size_cm")).toArray(), QJsonArray({2.5, 1.5}));

    /* move_angle：angle_a / angle_b。 */
    controller.requestMoveAngle(30.0, 15.0);
    QTRY_VERIFY(accepted.count() >= 3);
    QJsonObject angleRequest;
    for (const QJsonObject &request : stub.received)
        if (request.value(QStringLiteral("type")).toString() == QStringLiteral("move_angle"))
            angleRequest = request;
    const QJsonObject anglePayload = angleRequest.value(QStringLiteral("payload")).toObject();
    QCOMPARE(anglePayload.value(QStringLiteral("angle_a")).toDouble(), 30.0);
    QCOMPARE(anglePayload.value(QStringLiteral("angle_b")).toDouble(), 15.0);

    /* home：payload 为空对象。 */
    controller.requestMoveHome();
    QTRY_VERIFY(accepted.count() >= 4);
    QJsonObject homeRequest;
    for (const QJsonObject &request : stub.received)
        if (request.value(QStringLiteral("type")).toString() == QStringLiteral("home"))
            homeRequest = request;
    QCOMPARE(homeRequest.value(QStringLiteral("payload")).toObject(), QJsonObject());
    QCOMPARE(accepted.last().at(0).toString(), QStringLiteral("home"));

    /* 失败码：E_UNREACHABLE 只给中文原因，不得把服务判成不可用。 */
    stub.failNext = QStringLiteral("E_UNREACHABLE");
    const qint64 bad = controller.requestMoveAngle(0.0, 0.0);
    QVERIFY(bad > 0);
    QTRY_VERIFY(!rejected.isEmpty());
    QVERIFY2(rejected.last().at(0).toString().contains(QStringLiteral("恢复默认姿态")),
             qPrintable(rejected.last().at(0).toString()));
    QVERIFY2(controller.isReady(), "位置请求被拒后服务被误判为不可用");

    /* position_path.active=true：新位置请求必须被本地拦下，停止仍可发。 */
    stub.pathActive = true;
    QTRY_VERIFY(paths.last().at(0).toBool());
    rejected.clear();
    QVERIFY(controller.requestMoveAngle(10.0, 5.0) < 0);
    QVERIFY(controller.requestMoveHome() < 0);
    QTRY_VERIFY(!rejected.isEmpty());
    QVERIFY(rejected.last().at(0).toString().contains(QStringLiteral("执行中")));
    const int stopsBefore = stub.received.size();
    controller.stop();
    /* 轮询每 100 ms 还会插进 status 请求，不能拿“最后一条”当判据。 */
    QJsonObject stopRequest;
    QTRY_VERIFY(([&]() {
        for (int i = stopsBefore; i < stub.received.size(); ++i)
            if (stub.received.at(i).value(QStringLiteral("type")).toString()
                == QStringLiteral("stop"))
                return true;
        return false;
    })());
    for (int i = stopsBefore; i < stub.received.size(); ++i)
        if (stub.received.at(i).value(QStringLiteral("type")).toString() == QStringLiteral("stop"))
            stopRequest = stub.received.at(i);
    QCOMPARE(stopRequest.value(QStringLiteral("payload")).toObject(), QJsonObject());
    qInfo("ASSERT_POSITION_ENTRY_REQUESTS PASS");
    controller.deactivate();
}

QTEST_GUILESS_MAIN(ServiceTest)
#include "test_can_service.moc"