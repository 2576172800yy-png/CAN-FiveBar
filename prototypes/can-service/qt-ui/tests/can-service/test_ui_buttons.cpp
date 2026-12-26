#include <QtTest>
#include <QElapsedTimer>
#include <QLabel>
#include <QPointer>
#include <QPushButton>
#include <QStatusBar>
#include <QRadioButton>
#include <QScopedPointer>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include "../../mainwindow.h"
#include "../../servicejointcontroller.h"

/* b24-c01 / b29-c06：方向键与任务按钮的禁用可见性、掉线松开。
 * 用本机 TCP 替身驱动真实 MainWindow（offscreen 平台），只证明界面层的
 * 启用态/按住状态机/QSS 覆盖，不证明板上显示、不碰 CAN 总线、不动电机。
 * b29-c06 删除了左侧「▶正向/反向」两键与置零/故障复位按钮，因此这里从
 * 六键收敛为四键；断言口径未放宽，删掉的控件不再作为判据。 */
class UiButtonsTest : public QObject {
    Q_OBJECT
private slots:
    void notReadyDisablesKeys();
    void readyEnablesAxisAndTaskButtons();
    void readinessLossDuringHoldReleases();
    void stopFailureLocksKeysForWindow();
    void simulationModeDisablesAxisKeys();
    void estopCopyKeepsPhysicalStopWarning();
    void stylesheetPaintsDisabledStateGray();

private:
    struct Stub {
        QTcpServer server;
        QList<QJsonObject> requests;
        QByteArray buffer;
        /* 状态是否新鲜 / 心跳是否活跃：这两个开关就是“就绪”与“掉线”。 */
        bool feedbackFresh = false;
        bool heartbeatActive = true;
        /* stop/estop 的应答模式："ok" / "not_ready" / "silent"。 */
        QString stopMode = QStringLiteral("ok");

        QJsonObject statusPayload() const
        {
            QJsonObject axisA{{"counts", 1234}, {"angle_deg", 44.4},
                              {"mode", 1}, {"duty", 0}, {"fault", 0}};
            QJsonObject axisB{{"counts", -308}, {"angle_deg", -32.3},
                              {"mode", 1}, {"duty", 0}, {"fault", 0}};
            return QJsonObject{{"feedback_fresh", feedbackFresh},
                               {"heartbeat_active", heartbeatActive},
                               {"pose", QJsonObject{{"link_deg", QJsonArray{56.9, -32.3}},
                                                    {"tip_cm", QJsonArray{0.94, 3.43}},
                                                    {"reachable", true}}},
                               {"position_path", QJsonObject{{"active", false},
                                                             {"result", QJsonValue::Null}}},
                               {"default_pose_deg", QJsonArray{56.96, -32.31}},
                               {"counts_per_rev", 3432},
                               {"axes", QJsonObject{{"A", axisA}, {"B", axisB}}}};
        }

        int count(const QString &type, int from = 0) const
        {
            int total = 0;
            for (int i = qMax(0, from); i < requests.size(); ++i)
                if (requests.at(i).value("type").toString() == type) ++total;
            return total;
        }

        static void write(QTcpSocket *peer, const QJsonObject &object)
        {
            if (!peer || peer->state() != QAbstractSocket::ConnectedState) return;
            peer->write(QJsonDocument(object).toJson(QJsonDocument::Compact) + '\n');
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
                            if (stopMode == QStringLiteral("silent")) continue;
                            QJsonObject reply{{"id", req.value("id")}, {"type", type}};
                            if (stopMode == QStringLiteral("ok")) {
                                reply.insert("ok", true);
                                reply.insert("payload", QJsonObject{{"stopped", true}});
                            } else {
                                reply.insert("ok", false);
                                reply.insert("error", QJsonObject{{"code", "E_NOT_READY"},
                                                                  {"message", "停止未能送到总线"}});
                            }
                            write(peer, reply);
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

    struct Fixture {
        Stub stub;                        // 先建：URL 环境要在窗口构造前写入
        QScopedPointer<MainWindow> window; // 后建：构造即是“启动界面”
        ServiceJointController *service = nullptr;
        QPushButton *aForward = nullptr;
        QPushButton *aReverse = nullptr;
        QPushButton *bForward = nullptr;
        QPushButton *bReverse = nullptr;
        QPushButton *shapeExecute = nullptr;
        QPushButton *moveAngle = nullptr;
        QPushButton *home = nullptr;

        QPushButton *find(const QString &name) const
        {
            return window->findChild<QPushButton *>(name);
        }
        QList<QPushButton *> axisKeys() const
        {
            return QList<QPushButton *>{aForward, aReverse, bForward, bReverse};
        }
        QList<QPushButton *> taskButtons() const
        {
            return QList<QPushButton *>{shapeExecute, moveAngle, home};
        }
        bool allEnabled(const QList<QPushButton *> &buttons) const
        {
            for (QPushButton *button : buttons) if (!button->isEnabled()) return false;
            return true;
        }
        bool allDisabled(const QList<QPushButton *> &buttons) const
        {
            for (QPushButton *button : buttons) if (button->isEnabled()) return false;
            return true;
        }
        bool fourEnabled() const { return allEnabled(axisKeys()); }
        bool fourDisabled() const { return allDisabled(axisKeys()); }
        /* 直接 delete 一个仍连着 TCP 服务的窗口，在 VM 的 Qt 5.12.9 offscreen
         * 平台上会在 QBackingStore 析构时踩坏堆（用 baseline 源码同样复现，
         * 与本卡改动无关）。走生产关闭路径 closeEvent → deactivate 后再销毁
         * 是干净的，因此这里显式关闭并等事件落地。 */
        ~Fixture()
        {
            if (!window) return;
            window->close();
            QTest::qWait(150);
            window.reset();
            QTest::qWait(30);
        }
    };

    /* 每个用例一套独立替身与窗口：JOINT_BACKEND/JOINT_SERVICE_URL 必须在
     * MainWindow 构造前写入环境（构造函数里就会 selectActualMode → activate）。 */
    static bool prepare(Fixture &fixture, bool fresh, bool heartbeat);
};

bool UiButtonsTest::prepare(Fixture &fixture, bool fresh, bool heartbeat)
{
    fixture.stub.feedbackFresh = fresh;
    fixture.stub.heartbeatActive = heartbeat;
    fixture.stub.listen();
    qputenv("JOINT_BACKEND", "can_service");
    qunsetenv("JOINT_UI_GEOMETRY");
    qunsetenv("S16_UI_METRICS");
    fixture.window.reset(new MainWindow);
    fixture.window->resize(1024, 600);
    fixture.window->show();
    fixture.service = fixture.window->findChild<ServiceJointController *>();
    if (!fixture.service) return false;
    fixture.aForward = fixture.find(QStringLiteral("aForwardButton"));
    fixture.aReverse = fixture.find(QStringLiteral("aReverseButton"));
    fixture.bForward = fixture.find(QStringLiteral("bForwardButton"));
    fixture.bReverse = fixture.find(QStringLiteral("bReverseButton"));
    fixture.shapeExecute = fixture.find(QStringLiteral("shapeExecuteButton"));
    fixture.moveAngle = fixture.find(QStringLiteral("moveAngleButton"));
    fixture.home = fixture.find(QStringLiteral("homeButton"));
    for (QPushButton *button : fixture.axisKeys() + fixture.taskButtons())
        if (!button) return false;
    return true;
}

void UiButtonsTest::notReadyDisablesKeys()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, false, true));
    QTRY_VERIFY(fixture.service->isConnected());
    /* 等第一条 status 处理完：feedback_fresh=false → 未就绪。 */
    QTRY_VERIFY(!fixture.service->isReady());
    QVERIFY2(fixture.fourDisabled(), "未就绪时四个方向键仍有可用的");
    QVERIFY2(fixture.allDisabled(fixture.taskButtons()), "未就绪时示例/角度/回默认仍可按");
    QVERIFY2(fixture.window->findChild<QPushButton *>(QStringLiteral("emergencyButton"))->isEnabled(),
             "急停按钮不得被禁用");
    const QList<QPushButton *> modes =
        fixture.window->findChildren<QPushButton *>(QStringLiteral("modeButton"));
    QCOMPARE(modes.size(), 2);
    for (QPushButton *mode : modes)
        QVERIFY2(mode->isEnabled(), "模拟/实际模式按钮不得被禁用");
    QVERIFY(fixture.window->findChild<QRadioButton *>(QStringLiteral("speedLevel25"))->isEnabled());
    /* 点禁用键不得产生任何运动请求。 */
    const int baseline = fixture.stub.requests.size();
    for (QPushButton *button : fixture.axisKeys() + fixture.taskButtons())
        QTest::mouseClick(button, Qt::LeftButton);
    QTest::qWait(400);
    QCOMPARE(fixture.stub.count(QStringLiteral("jog_hold"), baseline), 0);
    QCOMPARE(fixture.stub.count(QStringLiteral("jog"), baseline), 0);
    QCOMPARE(fixture.stub.count(QStringLiteral("shape_path"), baseline), 0);
    QCOMPARE(fixture.stub.count(QStringLiteral("move_angle"), baseline), 0);
    QCOMPARE(fixture.stub.count(QStringLiteral("home"), baseline), 0);
    qInfo("ASSERT_NOT_READY_KEYS_DISABLED PASS");
}

void UiButtonsTest::readyEnablesAxisAndTaskButtons()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true, true));
    QTRY_VERIFY(fixture.service->isConnected());
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.fourEnabled());
    for (QPushButton *button : fixture.axisKeys())
        QVERIFY2(button->isEnabled(), qPrintable(button->objectName()));
    QTRY_VERIFY(fixture.allEnabled(fixture.taskButtons()));
    QVERIFY2(fixture.window->findChild<QLabel *>(QStringLiteral("modeNotice"))
                ->text().contains(QStringLiteral("控制器已就绪")),
             "就绪横幅未显示");
    qInfo("ASSERT_READY_KEYS_ENABLED PASS");
}

void UiButtonsTest::readinessLossDuringHoldReleases()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true, true));
    QTRY_VERIFY(fixture.service->isConnected());
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.fourEnabled());
    QTest::mousePress(fixture.aForward, Qt::LeftButton);
    QTRY_VERIFY(fixture.stub.count(QStringLiteral("jog_hold")) >= 1);
    /* 心跳掉线 → 就绪位翻 false。 */
    fixture.stub.heartbeatActive = false;
    QTRY_VERIFY_WITH_TIMEOUT(!fixture.service->isReady(), 4000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.stub.count(QStringLiteral("jog_release")) >= 1, 4000);
    QTest::mouseRelease(fixture.aForward, Qt::LeftButton);
    QVERIFY2(fixture.fourDisabled(), "掉线后四键仍有可用的");
    QVERIFY2(fixture.allDisabled(fixture.taskButtons()), "掉线后任务按钮仍可按");
    for (QTimer *timer : fixture.window->findChildren<QTimer *>())
        if (timer->interval() == 300) QVERIFY2(!timer->isActive(), "续期计时器没停");
    const int holdsAfterRelease = fixture.stub.count(QStringLiteral("jog_hold"));
    QTest::qWait(1000);
    QVERIFY2(fixture.stub.count(QStringLiteral("jog_hold")) == holdsAfterRelease,
             "按钮已禁用但旧按住动作仍在续发 jog_hold");
    /* 恢复就绪：四键与任务按钮重新可用，但不得自动续跑。 */
    fixture.stub.heartbeatActive = true;
    QTRY_VERIFY_WITH_TIMEOUT(fixture.service->isReady(), 6000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.fourEnabled(), 4000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.allEnabled(fixture.taskButtons()), 4000);
    QTest::qWait(800);
    QVERIFY2(fixture.stub.count(QStringLiteral("jog_hold")) == holdsAfterRelease,
             "恢复就绪后旧按住动作被自动重启了");
    qInfo("ASSERT_HOLD_RELEASED_ON_READINESS_LOSS PASS");
}

void UiButtonsTest::stopFailureLocksKeysForWindow()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true, true));
    QTRY_VERIFY(fixture.service->isConnected());
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.fourEnabled());
    fixture.stub.stopMode = QStringLiteral("not_ready");
    QTest::mouseClick(fixture.window->findChild<QPushButton *>(QStringLiteral("emergencyButton")),
                      Qt::LeftButton);
    QLabel *notice = fixture.window->findChild<QLabel *>(QStringLiteral("modeNotice"));
    QVERIFY(notice);
    QTRY_VERIFY_WITH_TIMEOUT(notice->text().contains(QStringLiteral("停止未确认，运动已锁定")), 4000);
    QVERIFY2(fixture.fourDisabled(), "停止未确认锁定窗内四键仍可按");
    QVERIFY2(fixture.allDisabled(fixture.taskButtons()), "停止未确认锁定窗内任务按钮仍可按");
    QTRY_VERIFY_WITH_TIMEOUT(!fixture.service->isReady(), 2000);
    /* 锁定窗 2.5 s 过后，status 恢复才重新启用。 */
    QTRY_VERIFY_WITH_TIMEOUT(fixture.service->isReady(), 8000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.fourEnabled(), 4000);
    QTRY_VERIFY_WITH_TIMEOUT(fixture.allEnabled(fixture.taskButtons()), 4000);
    qInfo("ASSERT_STOP_FAILURE_LOCK_WINDOW PASS");
}

void UiButtonsTest::simulationModeDisablesAxisKeys()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true, true));
    QTRY_VERIFY(fixture.service->isConnected());
    QTRY_VERIFY(fixture.service->isReady());
    QTRY_VERIFY(fixture.fourEnabled());
    QPushButton *sim = nullptr;
    for (QPushButton *button : fixture.window->findChildren<QPushButton *>())
        if (button->text() == QStringLiteral("模拟模式")) sim = button;
    QVERIFY(sim);
    QTest::mouseClick(sim, Qt::LeftButton);
    QTRY_VERIFY(!fixture.aForward->isEnabled());
    QVERIFY(!fixture.aReverse->isEnabled());
    QVERIFY(!fixture.bForward->isEnabled());
    QVERIFY(!fixture.bReverse->isEnabled());
    /* b29-c06：示例/角度/回默认在模拟模式下没有 CAN 服务可执行，一并禁用。 */
    QVERIFY2(fixture.allDisabled(fixture.taskButtons()), "模拟模式下任务按钮仍可按");
    QCOMPARE(fixture.stub.count(QStringLiteral("jog_hold")), 0);
    qInfo("ASSERT_SIM_MODE_AXIS_KEYS_DISABLED PASS");
}

/* b38-c05（P2/P3）：急停的安全文案由测试锁死——「不能替代实体急停」这句
 * 不允许因为界面改版被删、被缩短或被替换。点一次急停，状态栏必须出现原文。 */
void UiButtonsTest::estopCopyKeepsPhysicalStopWarning()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true, true));
    QTRY_VERIFY(fixture.service->isConnected());
    QTRY_VERIFY(fixture.service->isReady());
    QTest::mouseClick(fixture.window->findChild<QPushButton *>(QStringLiteral("emergencyButton")),
                      Qt::LeftButton);
    QString message;
    QTRY_VERIFY_WITH_TIMEOUT((message = fixture.window->statusBar()->currentMessage())
                                 .contains(QStringLiteral("不能替代实体急停")), 4000);
    QVERIFY2(message.contains(QStringLiteral("不能替代实体急停")),
             qPrintable(QStringLiteral("急停未提示实体急停边界：") + message));
    qInfo("ASSERT_ESTOP_PHYSICAL_WARNING PASS");
}

void UiButtonsTest::stylesheetPaintsDisabledStateGray()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, false, true));
    const QString qss = fixture.window->styleSheet();
    QVERIFY2(qss.contains(QStringLiteral("#aForwardButton:disabled")),
             "QSS 缺少 #aForwardButton:disabled");
    QVERIFY2(qss.contains(QStringLiteral("#bForwardButton:disabled")),
             "QSS 缺少 #bForwardButton:disabled");
    QVERIFY2(qss.contains(QStringLiteral("#aReverseButton:disabled")),
             "QSS 缺少 #aReverseButton:disabled");
    QVERIFY2(qss.contains(QStringLiteral("#bReverseButton:disabled")),
             "QSS 缺少 #bReverseButton:disabled");
    QVERIFY2(qss.contains(QStringLiteral("#shapeExecuteButton:disabled")),
             "QSS 缺少 #shapeExecuteButton:disabled");
    QVERIFY2(qss.contains(QStringLiteral("#moveAngleButton:disabled")),
             "QSS 缺少 #moveAngleButton:disabled");
    QVERIFY2(qss.contains(QStringLiteral("#homeButton:disabled")),
             "QSS 缺少 #homeButton:disabled");
    QVERIFY2(qss.contains(QStringLiteral("#7f8994")), "QSS 缺少禁用态灰色 #7f8994");
    qInfo("ASSERT_QSS_DISABLED_GRAY PASS");
}

QTEST_MAIN(UiButtonsTest)
#include "test_ui_buttons.moc"