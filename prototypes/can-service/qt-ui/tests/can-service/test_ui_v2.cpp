#include <QtTest>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPointer>
#include <QTimer>
#include <QPixmap>
#include <QPushButton>
#include <QScopedPointer>
#include <QTcpServer>
#include <QTcpSocket>
#include <QToolButton>
#include "../../mainwindow.h"
#include "../../poseview.h"
#include "../../servicejointcontroller.h"

/* b29-c06：CAN 构建三栏改版的界面入口测试（本机 TCP 替身 + offscreen）。
 * 只证明界面层的控件、JSON 形状、启用态与结果文案，不连板、不碰 CAN、
 * 不证明板上显示与真实轨迹。 */
class UiV2Test : public QObject {
    Q_OBJECT
private slots:
    void shapeComboHasTwoDefaults();
    void notReadyDisablesTaskEntries();
    void executeSendsLinePayload();
    void rectSendsRectPayload();
    void angleAndHomePayloads();
    void activePathDisablesAndResultRestores();
    void lateAckKeepsTerminalResult();
    /* b38-c10（缺陷 A）：非图形通路的终态也必须写进结果块。 */
    void homeResultReachesBlock();
    void angleResultReachesBlock();
    void posePlaceholderAndDraw();
    void emergencyStillSendsDuringPath();
    void escapeDoesNotCloseWindow();
    void statuswordShowsDash();
    void legacyControlsRemoved();
    void captureReviewShots();

private:
    struct Stub {
        QTcpServer server;
        QList<QJsonObject> requests;
        QByteArray buffer;
        bool feedbackFresh = true;
        bool pathActive = false;
        QString pathResult;
        QString stopMode = QStringLiteral("ok");
        bool reachable = true;
        QJsonArray linkDeg{56.96, -32.31};
        QJsonArray tipCm{0.9395, 3.4324};
        int groups = 3;
        /* b37-c08：受理回包延迟。板端实测存在「服务先把路径跑完、受理回包才到」
         * 的次序，界面不能因此把结果块从完成态覆盖回执行中。 */
        int ackDelayMs = 0;

        QJsonObject statusPayload() const
        {
            QJsonObject a{{"counts", -543}, {"angle_deg", 56.96}, {"mode", 2}, {"duty", 0}, {"fault", 0}};
            QJsonObject b{{"counts", -308}, {"angle_deg", -32.31}, {"mode", 2}, {"duty", 0}, {"fault", 0}};
            QJsonObject pose{{"link_deg", linkDeg},
                             {"tip_cm", reachable ? QJsonValue(tipCm) : QJsonValue(QJsonValue::Null)},
                             {"reachable", reachable}};
            return QJsonObject{{"feedback_fresh", feedbackFresh},
                               {"heartbeat_active", true},
                               {"axes", QJsonObject{{"A", a}, {"B", b}}},
                               {"pose", pose},
                               {"position_path", QJsonObject{{"active", pathActive},
                                                             {"result", pathResult.isEmpty()
                                                                            ? QJsonValue(QJsonValue::Null)
                                                                            : QJsonValue(pathResult)}}},
                               {"default_pose_deg", QJsonArray{56.96, -32.31}},
                               {"counts_per_rev", 3432}};
        }

        int count(const QString &type) const
        {
            int total = 0;
            for (const QJsonObject &request : requests)
                if (request.value(QStringLiteral("type")).toString() == type) ++total;
            return total;
        }

        QJsonObject last(const QString &type) const
        {
            QJsonObject found;
            for (const QJsonObject &request : requests)
                if (request.value(QStringLiteral("type")).toString() == type) found = request;
            return found;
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
                        QJsonObject reply{{"id", request.value(QStringLiteral("id"))}, {"type", type}};
                        if (type == QStringLiteral("status")) {
                            reply.insert(QStringLiteral("ok"), true);
                            reply.insert(QStringLiteral("payload"), statusPayload());
                        } else if (type == QStringLiteral("home")
                                   || type == QStringLiteral("move_angle")
                                   || type == QStringLiteral("shape_path")) {
                            reply.insert(QStringLiteral("ok"), true);
                            reply.insert(QStringLiteral("payload"),
                                         QJsonObject{{"accepted", true}, {"groups", groups}});
                        } else if (type == QStringLiteral("stop") || type == QStringLiteral("estop")) {
                            if (stopMode == QStringLiteral("silent")) continue;
                            reply.insert(QStringLiteral("ok"), true);
                            reply.insert(QStringLiteral("payload"), QJsonObject{{"stopped", true}});
                        } else {
                            reply.insert(QStringLiteral("ok"), true);
                            reply.insert(QStringLiteral("payload"), QJsonObject());
                        }
                        const QByteArray out =
                            QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n';
                        if (ackDelayMs > 0) {
                            QPointer<QTcpSocket> guard(peer);
                            QTimer::singleShot(ackDelayMs, peer, [guard, out]() {
                                if (guard && guard->state() == QAbstractSocket::ConnectedState)
                                    guard->write(out);
                            });
                        } else if (peer->state() == QAbstractSocket::ConnectedState) {
                            peer->write(out);
                        }
                    }
                });
            });
        }
    };

    struct Fixture {
        Stub stub;
        QScopedPointer<MainWindow> window;
        ServiceJointController *service = nullptr;
        PoseView *pose = nullptr;
        QComboBox *combo = nullptr;
        QDoubleSpinBox *spinA = nullptr;
        QDoubleSpinBox *spinB = nullptr;
        QPushButton *execute = nullptr;
        QPushButton *moveAngle = nullptr;
        QPushButton *home = nullptr;
        QLabel *result = nullptr;

        ~Fixture()
        {
            if (!window) return;
            window->close();
            QTest::qWait(150);
            window.reset();
            QTest::qWait(30);
        }
    };

    static bool prepare(Fixture &fixture, bool fresh);
    /* VM 上多个测试进程抢 CPU 时，100 ms 轮询偶尔会迟到 300 ms 触发「回读
     * 已过期」，界面短暂退回占位。等就绪稳定一段时间再断言/截图。 */
    static bool waitStableReady(Fixture &fixture, int stableMs = 800, int totalMs = 20000)
    {
        QElapsedTimer timer;
        timer.start();
        int since = -1;
        while (timer.elapsed() < totalMs) {
            QTest::qWait(60);
            if (fixture.service->isReady()) {
                if (since < 0) since = static_cast<int>(timer.elapsed());
                if (static_cast<int>(timer.elapsed()) - since >= stableMs) return true;
            } else {
                since = -1;
            }
        }
        return false;
    }
    static void pump(int ms) { QTest::qWait(ms); }
};

bool UiV2Test::prepare(Fixture &fixture, bool fresh)
{
    fixture.stub.feedbackFresh = fresh;
    fixture.stub.listen(&fixture.stub.server);
    qputenv("JOINT_BACKEND", "can_service");
    qunsetenv("JOINT_UI_GEOMETRY");
    qunsetenv("S16_UI_METRICS");
    fixture.window.reset(new MainWindow);
    fixture.window->resize(1024, 600);
    fixture.window->show();
    fixture.service = fixture.window->findChild<ServiceJointController *>();
    fixture.pose = fixture.window->findChild<PoseView *>(QStringLiteral("poseView"));
    fixture.combo = fixture.window->findChild<QComboBox *>(QStringLiteral("shapeCombo"));
    fixture.spinA = fixture.window->findChild<QDoubleSpinBox *>(QStringLiteral("angleASpin"));
    fixture.spinB = fixture.window->findChild<QDoubleSpinBox *>(QStringLiteral("angleBSpin"));
    fixture.execute = fixture.window->findChild<QPushButton *>(QStringLiteral("shapeExecuteButton"));
    fixture.moveAngle = fixture.window->findChild<QPushButton *>(QStringLiteral("moveAngleButton"));
    fixture.home = fixture.window->findChild<QPushButton *>(QStringLiteral("homeButton"));
    fixture.result = fixture.window->findChild<QLabel *>(QStringLiteral("shapeResultLabel"));
    QStringList missing;
    if (!fixture.service) missing << QStringLiteral("service");
    if (!fixture.pose) missing << QStringLiteral("poseView");
    if (!fixture.combo) missing << QStringLiteral("shapeCombo");
    if (!fixture.spinA) missing << QStringLiteral("angleASpin");
    if (!fixture.spinB) missing << QStringLiteral("angleBSpin");
    if (!fixture.execute) missing << QStringLiteral("shapeExecuteButton");
    if (!fixture.moveAngle) missing << QStringLiteral("moveAngleButton");
    if (!fixture.home) missing << QStringLiteral("homeButton");
    if (!fixture.result) missing << QStringLiteral("shapeResultLabel");
    if (!missing.isEmpty()) {
        qWarning().noquote() << "UI_V2_MISSING" << missing.join(QLatin1Char(' '));
        return false;
    }
    if (fresh && !waitStableReady(fixture)) {
        qWarning("UI_V2_NOT_STABLE_READY");
        return false;
    }
    return true;
}

void UiV2Test::shapeComboHasTwoDefaults()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QCOMPARE(fixture.combo->count(), 2);
    QCOMPARE(fixture.combo->currentIndex(), 0);
    QCOMPARE(fixture.combo->itemText(0), QStringLiteral("3 cm 短直线"));
    QCOMPARE(fixture.combo->itemText(1), QStringLiteral("2.5 x 1.5 cm 矩形"));
    QTRY_VERIFY(fixture.service->isReady());
    /* 角度框与默认姿态副标题来自 status。 */
    QTRY_COMPARE(fixture.spinA->value(), 56.96);
    QCOMPARE(fixture.spinB->value(), -32.31);
    QLabel *defaultPose = fixture.window->findChild<QLabel *>(QStringLiteral("defaultPoseLabel"));
    QVERIFY(defaultPose);
    QTRY_VERIFY(defaultPose->text().contains(QStringLiteral("56.96")));
    qInfo("ASSERT_SHAPE_COMBO_DEFAULTS PASS");
}

void UiV2Test::notReadyDisablesTaskEntries()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, false));
    QTRY_VERIFY(fixture.service->isConnected());
    QTRY_VERIFY(!fixture.service->isReady());
    QVERIFY2(!fixture.execute->isEnabled(), "未就绪时「执行」仍可按");
    QVERIFY2(!fixture.moveAngle->isEnabled(), "未就绪时「到位」仍可按");
    QVERIFY2(!fixture.home->isEnabled(), "未就绪时「恢复默认姿态」仍可按");
    QVERIFY(!fixture.combo->isEnabled());
    QVERIFY(!fixture.spinA->isEnabled());
    QVERIFY(!fixture.spinB->isEnabled());
    const int baseline = fixture.stub.count(QStringLiteral("shape_path"))
                         + fixture.stub.count(QStringLiteral("move_angle"))
                         + fixture.stub.count(QStringLiteral("home"));
    QTest::mouseClick(fixture.execute, Qt::LeftButton);
    QTest::mouseClick(fixture.moveAngle, Qt::LeftButton);
    QTest::mouseClick(fixture.home, Qt::LeftButton);
    QTest::qWait(300);
    QCOMPARE(fixture.stub.count(QStringLiteral("shape_path"))
             + fixture.stub.count(QStringLiteral("move_angle"))
             + fixture.stub.count(QStringLiteral("home")), baseline);
    qInfo("ASSERT_NOT_READY_TASK_ENTRIES_DISABLED PASS");
}

void UiV2Test::executeSendsLinePayload()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.execute->isEnabled());
    QCOMPARE(fixture.combo->currentIndex(), 0);
    QTest::mouseClick(fixture.execute, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("shape_path")) >= 1);
    const QJsonObject payload = fixture.stub.last(QStringLiteral("shape_path"))
                                    .value(QStringLiteral("payload")).toObject();
    QCOMPARE(payload.value(QStringLiteral("shape")).toString(), QStringLiteral("line"));
    QCOMPARE(payload.value(QStringLiteral("size_cm")).toArray(), QJsonArray({3.0, 0.0}));
    QCOMPARE(payload.value(QStringLiteral("direction")).toString(), QStringLiteral("right"));
    QTRY_VERIFY(fixture.result->text().contains(QStringLiteral("共 3 组")));
    qInfo("ASSERT_EXECUTE_LINE_JSON PASS");
}

void UiV2Test::rectSendsRectPayload()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.execute->isEnabled());
    fixture.stub.groups = 12;
    fixture.combo->setCurrentIndex(1);
    QTest::mouseClick(fixture.execute, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("shape_path")) >= 1);
    const QJsonObject payload = fixture.stub.last(QStringLiteral("shape_path"))
                                    .value(QStringLiteral("payload")).toObject();
    QCOMPARE(payload.value(QStringLiteral("shape")).toString(), QStringLiteral("rect"));
    QCOMPARE(payload.value(QStringLiteral("size_cm")).toArray(), QJsonArray({2.5, 1.5}));
    qInfo("ASSERT_RECT_JSON PASS");
}

void UiV2Test::angleAndHomePayloads()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.moveAngle->isEnabled());
    fixture.spinA->setValue(30.0);
    fixture.spinB->setValue(15.0);
    QTest::mouseClick(fixture.moveAngle, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("move_angle")) >= 1);
    const QJsonObject anglePayload = fixture.stub.last(QStringLiteral("move_angle"))
                                         .value(QStringLiteral("payload")).toObject();
    QCOMPARE(anglePayload.value(QStringLiteral("angle_a")).toDouble(), 30.0);
    QCOMPARE(anglePayload.value(QStringLiteral("angle_b")).toDouble(), 15.0);
    /* 等 status 把按钮放开（替身 active 一直 false），再点回默认。 */
    QTRY_VERIFY(fixture.home->isEnabled());
    QTest::mouseClick(fixture.home, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("home")) >= 1);
    QCOMPARE(fixture.stub.last(QStringLiteral("home")).value(QStringLiteral("payload")).toObject(),
             QJsonObject());
    qInfo("ASSERT_ANGLE_AND_HOME_JSON PASS");
}

void UiV2Test::activePathDisablesAndResultRestores()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.execute->isEnabled());
    QTest::mouseClick(fixture.execute, Qt::LeftButton);
    /* b36-c08（L3）：受理后结果块必须是「执行中」档（前缀 + 执行中底色），
     * 不是一行无声的灰字。 */
    QTRY_VERIFY(fixture.result->text().contains(QStringLiteral("【执行中】")));
    fixture.stub.pathActive = true;
    fixture.stub.pathResult.clear();
    QTRY_VERIFY(!fixture.execute->isEnabled());
    QTRY_VERIFY(fixture.execute->text().contains(QStringLiteral("图形执行中")));
    QVERIFY(!fixture.moveAngle->isEnabled());
    QVERIFY(!fixture.home->isEnabled());
    /* 执行态期间不点按钮（会触发新请求），直接注入结束态。 */
    fixture.stub.pathActive = false;
    fixture.stub.pathResult = QStringLiteral("reached");
    QTRY_VERIFY(fixture.result->text().contains(QStringLiteral("执行完成")));
    QVERIFY2(fixture.result->text().contains(QStringLiteral("【完成】")),
             "结果块缺少「完成」前缀");
    QTRY_VERIFY(fixture.execute->isEnabled());
    /* 轮询里可能有在途的 active=true 旧帧，等它落定后再比对文案。 */
    QTRY_COMPARE(fixture.execute->text(), QStringLiteral("执行"));
    qInfo("ASSERT_ACTIVE_PATH_GATE_AND_RESULT PASS");
}

/* b37-c08：板端实测的失败次序——服务把路径跑完并回了 status（active=false、
 * result=reached），受理回包才姗姗到达。界面若在回包处理里无条件写「已受理」，
 * 结果块就永远停在执行中（真机：2.5×1.5 cm 矩形跑完，提示一直显示执行中）。 */
void UiV2Test::lateAckKeepsTerminalResult()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.execute->isEnabled());

    /* 替身先把路径置成「已结束」，受理回包再延迟 1.2 s 才发。 */
    fixture.stub.pathActive = false;
    fixture.stub.pathResult = QStringLiteral("reached");
    fixture.stub.ackDelayMs = 1200;
    QTest::mouseClick(fixture.execute, Qt::LeftButton);

    QTRY_VERIFY_WITH_TIMEOUT(fixture.result->text().contains(QStringLiteral("执行完成")), 6000);
    /* 等迟到的受理回包真正落地，再确认结果块没有被覆盖回执行中。 */
    QTest::qWait(1600);
    QVERIFY2(fixture.result->text().contains(QStringLiteral("执行完成")),
             "迟到的受理回包把结果块从完成态覆盖回执行中");
    QVERIFY2(!fixture.result->text().contains(QStringLiteral("【执行中】")),
             "结果块前缀仍是执行中");
    qInfo("ASSERT_LATE_ACK_KEEPS_RESULT PASS");
}

/* b38-c10（缺陷 A）：c09 板端实测——「恢复默认姿态」服务侧日志已经
 * `position_path end reason=reached`，界面结果块却一直停在「【执行中】恢复默认姿态
 * 已受理」，连按两次都一样（shots/home-final.png / home2.png）。根因在
 * updatePositionPath 的终态分支：只有 m_activeIsShape 为真才写结果块，角度到位与
 * 回默认只往状态栏丢一句 8 s 就消失的消息，结果块永远停在受理那行。
 * 本例用替身走完「受理 → active=true → active=false/result=reached」整条链路。 */
void UiV2Test::homeResultReachesBlock()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.home->isEnabled());
    QTest::mouseClick(fixture.home, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("home")) >= 1);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.result->text().contains(QStringLiteral("恢复默认姿态已受理")), 6000);
    /* 服务开始跑这条路径，然后结束并回 reason=reached。 */
    fixture.stub.pathActive = true;
    fixture.stub.pathResult.clear();
    QTRY_VERIFY_WITH_TIMEOUT(!fixture.home->isEnabled(), 6000);
    fixture.stub.pathActive = false;
    fixture.stub.pathResult = QStringLiteral("reached");
    QTRY_VERIFY_WITH_TIMEOUT(fixture.result->text().contains(QStringLiteral("执行完成")), 8000);
    QVERIFY2(fixture.result->text().contains(QStringLiteral("【完成】")),
             "回默认姿态的结果块没有升到完成档");
    QVERIFY2(!fixture.result->text().contains(QStringLiteral("【执行中】")),
             "回默认姿态的结果块仍停在执行中档");
    QVERIFY2(!fixture.result->text().contains(QStringLiteral("已受理")),
             "回默认姿态的结果块仍停在受理文案");
    QTRY_VERIFY(fixture.home->isEnabled());
    /* b38-c10：离屏截图（设 S16_SHOT_DIR 才写），供报告直接贴证据。 */
    const QString shotDir = qEnvironmentVariable("S16_SHOT_DIR");
    if (!shotDir.isEmpty()) {
        QTest::qWait(120);
        QVERIFY2(fixture.window->grab().save(shotDir + QStringLiteral("/b38c10-home-result.png")),
                 "回默认姿态完成态截图写盘失败");
    }
    qInfo("ASSERT_HOME_RESULT_BLOCK PASS");
}

void UiV2Test::angleResultReachesBlock()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.moveAngle->isEnabled());
    fixture.spinA->setValue(90.0);
    fixture.spinB->setValue(45.0);
    QTest::mouseClick(fixture.moveAngle, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("move_angle")) >= 1);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.result->text().contains(QStringLiteral("角度到位已受理")), 6000);
    fixture.stub.pathActive = true;
    fixture.stub.pathResult.clear();
    QTRY_VERIFY_WITH_TIMEOUT(!fixture.moveAngle->isEnabled(), 6000);
    fixture.stub.pathActive = false;
    fixture.stub.pathResult = QStringLiteral("reached");
    QTRY_VERIFY_WITH_TIMEOUT(fixture.result->text().contains(QStringLiteral("执行完成")), 8000);
    QVERIFY2(fixture.result->text().contains(QStringLiteral("【完成】")),
             "角度到位的结果块没有升到完成档");
    QVERIFY2(!fixture.result->text().contains(QStringLiteral("已受理")),
             "角度到位的结果块仍停在受理文案");
    const QString shotDir = qEnvironmentVariable("S16_SHOT_DIR");
    if (!shotDir.isEmpty()) {
        QTest::qWait(120);
        QVERIFY2(fixture.window->grab().save(shotDir + QStringLiteral("/b38c10-angle-result.png")),
                 "角度到位完成态截图写盘失败");
    }
    qInfo("ASSERT_ANGLE_RESULT_BLOCK PASS");
}

void UiV2Test::posePlaceholderAndDraw()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    fixture.stub.reachable = false;
    fixture.stub.linkDeg = QJsonArray{12.0, -40.0};
    QTRY_VERIFY_WITH_TIMEOUT(!fixture.pose->hasPose(), 8000);
    QVERIFY(fixture.pose->trailCount() == 0);
    /* 注入可解姿态：不崩、进入可解态并累积末端轨迹。 */
    fixture.stub.reachable = true;
    fixture.stub.linkDeg = QJsonArray{56.96, -32.31};
    fixture.stub.tipCm = QJsonArray{0.9395, 3.4324};
    QTRY_VERIFY_WITH_TIMEOUT(fixture.pose->hasPose(), 10000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.pose->trailCount() >= 1, 10000);
    fixture.stub.tipCm = QJsonArray{1.2, 3.9};
    QTRY_VERIFY_WITH_TIMEOUT(fixture.pose->trailCount() >= 2, 10000);
    qInfo("ASSERT_POSE_PLACEHOLDER_AND_TRAIL PASS");
}

void UiV2Test::emergencyStillSendsDuringPath()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    fixture.stub.pathActive = true;
    QTRY_VERIFY(!fixture.execute->isEnabled());
    QPushButton *emergency = fixture.window->findChild<QPushButton *>(QStringLiteral("emergencyButton"));
    QVERIFY(emergency);
    QVERIFY2(emergency->isEnabled(), "位置动作执行中急停被禁用");
    QTest::mouseClick(emergency, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("estop")) >= 1);
    qInfo("ASSERT_ESTOP_SENDS_DURING_PATH PASS");
}

void UiV2Test::escapeDoesNotCloseWindow()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QVERIFY(fixture.window->isVisible());
    QTest::keyClick(fixture.window.data(), Qt::Key_Escape);
    QTest::qWait(200);
    QVERIFY2(fixture.window->isVisible(), "Esc 把 CAN 构建的窗口关掉了");
    qInfo("ASSERT_ESC_IGNORED PASS");
}

void UiV2Test::statuswordShowsDash()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY(fixture.service->isReady());
    QLabel *word = fixture.window->findChild<QLabel *>(QStringLiteral("statuswordValue"));
    QVERIFY(word);
    QTRY_COMPARE(word->text(), QStringLiteral("—"));
    qInfo("ASSERT_STATUSWORD_DASH PASS");
}

/* b32-c01：板端构建不得再有「显示置零 / 驱动故障复位 / 目标速度输入框」这三类
 * 摆设或误导入口，也不得再出现第二组「▶ 正向 / 反向」一次性脉冲键。
 * 这里逐个按 objectName 断言不存在，并按文本断言没有残留文案，
 * 免得哪天有人把 EtherCAT 单轴的控件搬回 CAN 构建而没人发现。 */
void UiV2Test::legacyControlsRemoved()
{
    MainWindow window;
    window.resize(1024, 600);
    const QStringList gone{QStringLiteral("speedInput"), QStringLiteral("startButton"),
                           QStringLiteral("reverseButton"), QStringLiteral("resetButton"),
                           QStringLiteral("faultResetButton")};
    for (const QString &name : gone)
        QVERIFY2(!window.findChild<QWidget *>(name), qPrintable(QStringLiteral("仍存在: ") + name));
    const QStringList deadTexts{QStringLiteral("目标速度"), QStringLiteral("显示置零"),
                                QStringLiteral("驱动故障复位"), QStringLiteral("▶")};
    for (QLabel *label : window.findChildren<QLabel *>())
        for (const QString &dead : deadTexts)
            QVERIFY2(!label->text().contains(dead),
                     qPrintable(QStringLiteral("残留文案: ") + label->text()));
    for (QPushButton *button : window.findChildren<QPushButton *>())
        for (const QString &dead : deadTexts)
            QVERIFY2(!button->text().contains(dead),
                     qPrintable(QStringLiteral("残留文案: ") + button->text()));
    /* 方向入口只剩 A/B 四键一组，且都在「按住点动」面板里。 */
    const QStringList axes{QStringLiteral("aForwardButton"), QStringLiteral("aReverseButton"),
                           QStringLiteral("bForwardButton"), QStringLiteral("bReverseButton")};
    int directionButtons = 0;
    for (QPushButton *button : window.findChildren<QPushButton *>())
        if (button->text().contains(QStringLiteral("正向")) || button->text().contains(QStringLiteral("反向")))
            ++directionButtons;
    QCOMPARE(directionButtons, axes.size());
    for (const QString &name : axes) QVERIFY(window.findChild<QWidget *>(name));
    qInfo("ASSERT_LEGACY_CONTROLS_REMOVED PASS");
}

/* 两张开机截图：静止态、执行态（注入 pose 与 position_path.active=true）。
 * 只有设置 S16_SHOT_DIR 时才写盘，平时不产生文件。 */
void UiV2Test::captureReviewShots()
{
    const QString directory = qEnvironmentVariable("S16_SHOT_DIR");
    if (directory.isEmpty()) QSKIP("S16_SHOT_DIR 未设置，跳过截图");
    QVERIFY(QDir().mkpath(directory));
    Fixture fixture;
    QVERIFY(prepare(fixture, true));
    QTRY_VERIFY_WITH_TIMEOUT(fixture.service->isReady(), 8000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.pose->hasPose(), 8000);
    QTest::qWait(700);
    QLabel *aAngle = fixture.window->findChild<QLabel *>(QStringLiteral("canAxisAAngle"));
    QLabel *aCounts = fixture.window->findChild<QLabel *>(QStringLiteral("canAxisACounts"));
    QVERIFY(aAngle && aCounts);
    QTRY_VERIFY_WITH_TIMEOUT(aCounts->text() != QStringLiteral("—"), 8000);
    QPixmap still = fixture.window->grab();
    QCOMPARE(still.size(), QSize(1024, 600));
    QVERIFY(still.save(directory + QStringLiteral("/ui-v2-1024x600-static.png")));
    /* b37-c05（M4）：演示模式单跑一张。同一 ELF，用 S16_DEMO_MODE=1 启动时整屏
     * 应只差「诊断行与详情入口消失、A/B 角度 24px」；与上面那张 static 一一对照。
     * 不设该变量时这段不触发。 */
    if (qEnvironmentVariable("S16_DEMO_MODE") == QStringLiteral("1")) {
        QWidget *toggle = fixture.window->findChild<QWidget *>(QStringLiteral("aDetailToggle"));
        QLabel *demoAngle = fixture.window->findChild<QLabel *>(QStringLiteral("canAxisAAngle"));
        qInfo().noquote() << "SHOT_DEMO anglePx=" << (demoAngle ? demoAngle->font().pixelSize() : -1)
                          << "toggleVisible=" << (toggle && toggle->isVisible());
        QPixmap demo = fixture.window->grab();
        QCOMPARE(demo.size(), QSize(1024, 600));
        QVERIFY(demo.save(directory + QStringLiteral("/ui-v2-1024x600-demo.png")));
    }
    /* 执行态：先发起示例（此时路径尚未激活），再换一组姿态并让
     * position_path.active=true，抓“图形执行中”的状态。 */
    fixture.stub.groups = 12;
    QTest::mouseClick(fixture.execute, Qt::LeftButton);
    /* 立刻把路径标成进行中：否则下一次 status（active=false）会把按钮文案
     * 复位成「执行」，抓不到执行态。 */
    fixture.stub.pathActive = true;
    QTRY_VERIFY(fixture.execute->text().contains(QStringLiteral("图形执行中")));
    fixture.stub.linkDeg = QJsonArray{78.0, -55.0};
    fixture.stub.tipCm = QJsonArray{2.1, 4.6};
    QTest::qWait(500);
    qInfo().noquote() << "SHOT_AXIS angle=" << aAngle->text() << "counts=" << aCounts->text();
    QTRY_VERIFY_WITH_TIMEOUT(aCounts->text() != QStringLiteral("—"), 10000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.pose->hasPose(), 8000);
    QPixmap running = fixture.window->grab();
    QCOMPARE(running.size(), QSize(1024, 600));
    QVERIFY(running.save(directory + QStringLiteral("/ui-v2-1024x600-running.png")));
    /* b37-c05（M3 交付面）：轴卡「详情」展开态。点两下折叠键，五行全显，
     * 抓一张供人工确认展开后不叠压、模式行不再只是一个整数。 */
    if (qEnvironmentVariable("S16_DEMO_MODE") != QStringLiteral("1")) {
        for (const char *toggleName : {"aDetailToggle", "bDetailToggle"}) {
            QToolButton *toggle = fixture.window->findChild<QToolButton *>(
                QString::fromLatin1(toggleName));
            QVERIFY(toggle);
            QTest::mouseClick(toggle, Qt::LeftButton);
        }
        QTest::qWait(400);
        QLabel *aMode = fixture.window->findChild<QLabel *>(QStringLiteral("canAxisAMode"));
        qInfo().noquote() << "SHOT_DETAIL aMode=" << (aMode ? aMode->text() : QString())
                          << "counts=" << aCounts->text();
        QPixmap detail = fixture.window->grab();
        QCOMPARE(detail.size(), QSize(1024, 600));
        QVERIFY(detail.save(directory + QStringLiteral("/ui-v2-1024x600-detail.png")));
        /* 收起，让后面那张模拟模式态与常态同一视觉基准。 */
        for (const char *toggleName : {"aDetailToggle", "bDetailToggle"}) {
            if (QToolButton *toggle = fixture.window->findChild<QToolButton *>(
                    QString::fromLatin1(toggleName)))
                QTest::mouseClick(toggle, Qt::LeftButton);
        }
        QTest::qWait(400);
    }
    /* b37-c03（L6 交付面）：模拟模式横幅态——点「模拟模式」后横幅换成醒目提示、
     * 四键与三任务键置灰。抓一张供人工确认「误点之后一眼看见怎么点回去」。 */
    QPushButton *simButton = nullptr;
    for (QPushButton *button :
         fixture.window->findChildren<QPushButton *>(QStringLiteral("modeButton")))
        if (button->text().contains(QStringLiteral("模拟"))) simButton = button;
    QLabel *notice = fixture.window->findChild<QLabel *>(QStringLiteral("modeNotice"));
    QVERIFY(simButton && notice);
    QTest::mouseClick(simButton, Qt::LeftButton);
    QTest::qWait(700);
    qInfo().noquote() << "SHOT_SIMMODE banner=" << notice->text();
    QPixmap simMode = fixture.window->grab();
    QCOMPARE(simMode.size(), QSize(1024, 600));
    QVERIFY(simMode.save(directory + QStringLiteral("/ui-v2-1024x600-simmode.png")));
    qInfo().noquote() << "SHOT_DIR" << directory;
}

QTEST_MAIN(UiV2Test)
#include "test_ui_v2.moc"