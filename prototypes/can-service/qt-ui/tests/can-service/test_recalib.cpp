#include <QtTest>
#include <QElapsedTimer>
#include <QFontMetrics>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QScopedPointer>
#include <QStatusBar>
#include <QTcpServer>
#include <QTcpSocket>
#include "../../mainwindow.h"
#include "../../servicejointcontroller.h"

/* b33-c04：界面兜底（续接提示 + 「以默认姿态重标定」）的界面层测试。
 * 本机 TCP 替身 + offscreen，只证明界面发出的 JSON、两段确认、提示行文案与
 * 失败反馈；不接板、不碰 CAN、不证明板上显示与真实基准文件写入。 */
/* b38-c04：v3 右卡只有 193 px 内宽，长文案在控件里会被省略；语义断言要读全文。
 * 编辑文案由 setFullText() 挂到 b37FullText 动态属性上，读不到就退回 text()。 */
static QString baseFullText(const QLabel *label)
{
    const QString full = label->property("b37FullText").toString();
    return full.isEmpty() ? label->text() : full;
}

class RecalibTest : public QObject {
    Q_OBJECT
private slots:
    void recalibButtonTwoStageSendsDefaultAngles();
    void currentCalibStillSendsEmptyPayload();
    void confirmWindowExpiresWithoutSending();
    void hintRowShowsContinuityRestored();
    void hintRowAndRecalibStayInsideWindowWithText();
    void hintRowShowsBaseStale();
    void hintRowShowsLimitHint();
    void recalibFailureShowsServerMessage();

private:
    struct Stub {
        QTcpServer server;
        QList<QJsonObject> requests;
        QByteArray buffer;
        /* status 的两个新标志：测试按用例改这两个值，界面应按变化更新提示行。 */
        bool continuityRestored = false;
        bool baseStale = false;
        /* b42-c01：服务端 limit_hint（空串=无警告）。 */
        QString limitHint;
        /* 基准显示文案用的角度（布局用例取更长的负数，验证折行不被裁切）。 */
        QJsonArray baseAngles{120.0, 60.0};
        /* set_base 应答：ok 时回 base 对象；失败时回服务端中文原因。 */
        bool setBaseOk = true;
        QString setBaseError = QStringLiteral("基准文件写入失败：磁盘只读");

        QJsonObject statusPayload() const
        {
            QJsonObject a{{"counts", -543}, {"angle_deg", 120.0}, {"mode", 2}, {"duty", 0}, {"fault", 0}};
            QJsonObject b{{"counts", 191}, {"angle_deg", 60.0}, {"mode", 2}, {"duty", 0}, {"fault", 0}};
            QJsonObject pose{{"link_deg", QJsonArray{56.96, -32.31}},
                             {"tip_cm", QJsonArray{0.9395, 3.4324}},
                             {"reachable", true}};
            QJsonObject continuity{{"restored", continuityRestored},
                                   {"at", continuityRestored
                                              ? QJsonValue(QStringLiteral("2026-11-21T03:00:00+08:00"))
                                              : QJsonValue(QJsonValue::Null)}};
            return QJsonObject{{"feedback_fresh", true},
                               {"heartbeat_active", true},
                               {"axes", QJsonObject{{"A", a}, {"B", b}}},
                               {"pose", pose},
                               {"continuity", continuity},
                               {"base_stale", baseStale},
                               {"limit_hint", limitHint},
                               {"position_path", QJsonObject{{"active", false},
                                                             {"result", QJsonValue(QJsonValue::Null)}}},
                               {"default_pose_deg", QJsonArray{120.0, 60.0}},
                               {"counts_per_rev", 3432},
                               {"base", QJsonObject{{"angles", baseAngles},
                                                    {"counts", QJsonArray{-122, 496}},
                                                    {"set_at", QStringLiteral("2026-11-21T03:00:00+08:00")},
                                                    {"source", QStringLiteral("file")}}}};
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
                        } else if (type == QStringLiteral("set_base")) {
                            if (setBaseOk) {
                                reply.insert(QStringLiteral("ok"), true);
                                reply.insert(QStringLiteral("payload"),
                                             QJsonObject{{"base", QJsonObject{{"angles", QJsonArray{120.0, 60.0}},
                                                                              {"counts", QJsonArray{-122, 496}},
                                                                              {"set_at", QStringLiteral("2026-11-21T03:00:00+08:00")},
                                                                              {"source", QStringLiteral("file")}}}});
                            } else {
                                reply.insert(QStringLiteral("ok"), false);
                                reply.insert(QStringLiteral("error"),
                                             QJsonObject{{"code", QStringLiteral("E_BASE_WRITE")},
                                                         {"message", setBaseError}});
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
        QPushButton *recalib = nullptr;
        QPushButton *currentCalib = nullptr;
        QLabel *hintLabel = nullptr;
        QLabel *baseLabel = nullptr;

        ~Fixture()
        {
            if (!window) return;
            window->close();
            QTest::qWait(150);
            window.reset();
            QTest::qWait(30);
        }
    };

    static bool prepare(Fixture &fixture, bool continuityRestored = false, bool baseStale = false)
    {
        fixture.stub.continuityRestored = continuityRestored;
        fixture.stub.baseStale = baseStale;
        fixture.stub.listen(&fixture.stub.server);
        qputenv("JOINT_BACKEND", "can_service");
        qunsetenv("JOINT_UI_GEOMETRY");
        qunsetenv("S16_UI_METRICS");
        fixture.window.reset(new MainWindow);
        fixture.window->resize(1024, 600);
        fixture.window->show();
        fixture.service = fixture.window->findChild<ServiceJointController *>();
        fixture.recalib = fixture.window->findChild<QPushButton *>(QStringLiteral("recalibDefaultButton"));
        fixture.currentCalib = fixture.window->findChild<QPushButton *>(QStringLiteral("calibBaseButton"));
        fixture.hintLabel = fixture.window->findChild<QLabel *>(QStringLiteral("stateHintLabel"));
        fixture.baseLabel = fixture.window->findChild<QLabel *>(QStringLiteral("calibBaseLabel"));
        QStringList missing;
        if (!fixture.service) missing << QStringLiteral("service");
        if (!fixture.recalib) missing << QStringLiteral("recalibDefaultButton");
        if (!fixture.currentCalib) missing << QStringLiteral("calibBaseButton");
        if (!fixture.hintLabel) missing << QStringLiteral("stateHintLabel");
        if (!fixture.baseLabel) missing << QStringLiteral("calibBaseLabel");
        if (!missing.isEmpty()) {
            qWarning().noquote() << "RECALIB_TEST_MISSING" << missing.join(QLatin1Char(' '));
            return false;
        }
        QElapsedTimer timer;
        timer.start();
        int since = -1;
        while (timer.elapsed() < 20000) {
            QTest::qWait(60);
            if (fixture.service->isReady()) {
                if (since < 0) since = static_cast<int>(timer.elapsed());
                if (static_cast<int>(timer.elapsed()) - since >= 800) break;
            } else {
                since = -1;
            }
        }
        if (!fixture.service->isReady()) {
            qWarning("RECALIB_TEST_NOT_READY");
            return false;
        }
        return true;
    }
};

void RecalibTest::recalibButtonTwoStageSendsDefaultAngles()
{
    Fixture fixture;
    QVERIFY(prepare(fixture));
    QVERIFY(fixture.recalib->isEnabled());
    QCOMPARE(fixture.recalib->text(), QStringLiteral("以默认姿态重标定"));
    /* 第一段：只进确认态，绝不发请求。 */
    QTest::mouseClick(fixture.recalib, Qt::LeftButton);
    QTest::qWait(300);
    QCOMPARE(fixture.stub.count(QStringLiteral("set_base")), 0);
    QCOMPARE(fixture.recalib->text(), QStringLiteral("再点一次确认"));
    QVERIFY2(baseFullText(fixture.baseLabel).contains(QStringLiteral("120.00")),
             qPrintable(QStringLiteral("确认提示未说明默认姿态角度：") + baseFullText(fixture.baseLabel)));
    /* b37-c05（M5）：确认态那一行必须整句放下，不再靠 ElideLabel 的省略兜底。
     * 断言用渲染后的真实宽度；另外打印 ×1.25 的板端估算法，供报告核对余量。 */
    {
        const QString confirmText = fixture.baseLabel->text();
        const QFontMetrics confirmMetrics(fixture.baseLabel->font());
        const int rendered = confirmMetrics.horizontalAdvance(confirmText);
        const int boardGuess = qRound(rendered * 1.25);
        qInfo().noquote() << "CONFIRM_TEXT_FIT text=" << confirmText
                          << "rendered=" << rendered << "board_x1.25=" << boardGuess
                          << "available=" << fixture.baseLabel->width();
        QVERIFY2(!confirmText.contains(QStringLiteral("…")),
                 qPrintable(QStringLiteral("确认文案被省略：") + confirmText));
        QVERIFY2(rendered <= fixture.baseLabel->width(),
                 qPrintable(QStringLiteral("确认文案超出卡内可用宽度：%1 > %2")
                                .arg(rendered).arg(fixture.baseLabel->width())));
    }
    /* 第二段：5 s 内再点一次 → set_base 带上固定 angle_a/angle_b。 */
    QTest::mouseClick(fixture.recalib, Qt::LeftButton);
    QTRY_COMPARE(fixture.stub.count(QStringLiteral("set_base")), 1);
    const QJsonObject request = fixture.stub.last(QStringLiteral("set_base"));
    QCOMPARE(request.value(QStringLiteral("type")).toString(), QStringLiteral("set_base"));
    const QJsonObject payload = request.value(QStringLiteral("payload")).toObject();
    QCOMPARE(payload.size(), 2);
    QCOMPARE(payload.value(QStringLiteral("angle_a")).toDouble(), 120.0);
    QCOMPARE(payload.value(QStringLiteral("angle_b")).toDouble(), 60.0);
    QCOMPARE(payload.keys().contains(QStringLiteral("angle_a")), true);
    QCOMPARE(payload.keys().contains(QStringLiteral("angle_b")), true);
    /* 成功反馈：中文成功文案 + 按钮复位。VM 上偶发应答晚于 5 s（载入重时），
     * 断言放宽到 12 s——它不是超时契约，只等界面把服务端文案写上去。
     * b37-c01：基准文案改单行省略，失败时把原文/tooltip/控件宽度一起打出来，
     * 免得「省略把关键字吃掉」这种问题只能靠猜。 */
    QElapsedTimer ackTimer;
    ackTimer.start();
    while (!fixture.baseLabel->text().contains(QStringLiteral("基准已设"))
           && ackTimer.elapsed() < 12000)
        QTest::qWait(50);
    QVERIFY2(fixture.baseLabel->text().contains(QStringLiteral("基准已设")),
             qPrintable(QStringLiteral("成功文案没写上：text='") + fixture.baseLabel->text()
                        + QStringLiteral("' tooltip='") + fixture.baseLabel->toolTip()
                        + QStringLiteral("' w=") + QString::number(fixture.baseLabel->width())
                        + QStringLiteral(" rc=") + QString::number(fixture.window->width()) + QStringLiteral("x")
                        + QString::number(fixture.window->height())));
    QTRY_COMPARE(fixture.recalib->text(), QStringLiteral("以默认姿态重标定"));
    qInfo("ASSERT_RECALIB_TWO_STAGE_ANGLES PASS");
}

void RecalibTest::currentCalibStillSendsEmptyPayload()
{
    Fixture fixture;
    QVERIFY(prepare(fixture));
    QVERIFY(fixture.currentCalib->isEnabled());
    QTest::mouseClick(fixture.currentCalib, Qt::LeftButton);
    QTest::qWait(300);
    QCOMPARE(fixture.stub.count(QStringLiteral("set_base")), 0);
    QCOMPARE(fixture.currentCalib->text(), QStringLiteral("再点一次确认"));
    QTest::mouseClick(fixture.currentCalib, Qt::LeftButton);
    QTRY_COMPARE(fixture.stub.count(QStringLiteral("set_base")), 1);
    /* 既有语义不变：仍用「当前显示角度」，payload 为空对象。 */
    const QJsonObject payload = fixture.stub.last(QStringLiteral("set_base"))
                                    .value(QStringLiteral("payload")).toObject();
    QCOMPARE(payload.isEmpty(), true);
    QTRY_COMPARE(fixture.currentCalib->text(), QStringLiteral("标定零点"));
    qInfo("ASSERT_CURRENT_CALIB_EMPTY_PAYLOAD PASS");
}

void RecalibTest::confirmWindowExpiresWithoutSending()
{
    Fixture fixture;
    QVERIFY(prepare(fixture));
    QTest::mouseClick(fixture.recalib, Qt::LeftButton);
    QCOMPARE(fixture.recalib->text(), QStringLiteral("再点一次确认"));
    QTest::qWait(5400);
    QCOMPARE(fixture.stub.count(QStringLiteral("set_base")), 0);
    QCOMPARE(fixture.recalib->text(), QStringLiteral("以默认姿态重标定"));
    QVERIFY2(!fixture.baseLabel->text().contains(QStringLiteral("再点一次")),
             qPrintable(QStringLiteral("5 s 后确认提示未撤掉：") + fixture.baseLabel->text()));
    qInfo("ASSERT_RECALIB_CONFIRM_EXPIRES PASS");
}

void RecalibTest::hintRowShowsContinuityRestored()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, true, false));
    QVERIFY(fixture.hintLabel->isVisible());
    QTRY_VERIFY2(fixture.hintLabel->text().contains(QStringLiteral("已按关机前姿态恢复")),
                 qPrintable(QStringLiteral("续接提示缺失：") + fixture.hintLabel->text()));
    QVERIFY2(fixture.hintLabel->text().contains(QStringLiteral("以默认姿态重标定")),
             qPrintable(QStringLiteral("续接提示未指向新按钮：") + fixture.hintLabel->text()));
    /* 续接标志消失（例如已人工处理）→ 提示行回到空文本，不残留旧话。 */
    fixture.stub.continuityRestored = false;
    QTRY_VERIFY(fixture.hintLabel->text().isEmpty());
    qInfo("ASSERT_HINT_CONTINUITY_RESTORED PASS");
}

/* 卡片约束 5 的持续检查：提示行显示最长文案时，1024×600 下的新提示行与新按钮
 * 仍不得越界、不得与姿态画布/按钮行重叠（几何断言框架在 test_can_hold 里跑，
 * 但那条路径的 status 没有 continuity/base_stale，提示行是空文本）。 */
void RecalibTest::hintRowAndRecalibStayInsideWindowWithText()
{
    Fixture fixture;
    /* 取更长的负数角度，让「基准 A=… B=…（文件）」折到最多行，验证不被裁切。 */
    fixture.stub.baseAngles = QJsonArray{-120.0, -60.0};
    QVERIFY(prepare(fixture, true, false));
    QTRY_VERIFY(fixture.hintLabel->text().contains(QStringLiteral("已按关机前姿态恢复")));
    QTRY_VERIFY(baseFullText(fixture.baseLabel).contains(QStringLiteral("-120.00")));
    QTest::qWait(400);
    QWidget *window = fixture.window.data();
    QWidget *poseView = window->findChild<QWidget *>(QStringLiteral("poseView"));
    QWidget *calibLabel = window->findChild<QWidget *>(QStringLiteral("calibBaseLabel"));
    QWidget *axisPanel = window->findChild<QWidget *>(QStringLiteral("posePanel"));
    QWidget *emergency = window->findChild<QWidget *>(QStringLiteral("emergencyButton"));
    QVERIFY(poseView && calibLabel && axisPanel && emergency);
    auto rectInWindow = [window](QWidget *widget) {
        return QRect(widget->mapTo(window, QPoint(0, 0)), widget->size());
    };
    const QRect hintRect = rectInWindow(fixture.hintLabel);
    const QRect poseRect = rectInWindow(poseView);
    const QRect calibButtonRect = rectInWindow(fixture.currentCalib);
    const QRect recalibRect = rectInWindow(fixture.recalib);
    const QRect calibLabelRect = rectInWindow(calibLabel);
    const QRect axisRect = rectInWindow(axisPanel);
    const QRect emergencyRect = rectInWindow(emergency);
    qInfo().noquote() << "GEOM_HINT_WINDOW" << window->width() << "x" << window->height();
    qInfo().noquote() << "GEOM_HINT stateHintLabel" << hintRect << "hfw="
                      << fixture.hintLabel->heightForWidth(hintRect.width());
    qInfo().noquote() << "GEOM_HINT poseView" << poseRect;
    qInfo().noquote() << "GEOM_HINT calibBaseButton" << calibButtonRect;
    qInfo().noquote() << "GEOM_HINT recalibDefaultButton" << recalibRect;
    qInfo().noquote() << "GEOM_HINT calibBaseLabel" << calibLabelRect;
    auto inside = [window](const QRect &rect) {
        return rect.x() >= 0 && rect.y() >= 0
               && rect.right() < window->width() && rect.bottom() < window->height();
    };
    QVERIFY2(inside(hintRect), "提示行越界");
    QVERIFY2(inside(recalibRect), "新按钮越界");
    QVERIFY2(inside(poseRect), "姿态画布越界");
    QVERIFY2(inside(calibLabelRect), "基准文案越界");
    QVERIFY2(inside(axisRect) && inside(emergencyRect), "既有控件水位被挤动");
    /* v3 §三·五：提示条不再是画布下方独立一行，而是画在画布内部的底部横条，
     * 所以改成「必须完整落在画布内」——与它重叠是设计要求，越界才是缺陷。 */
    QVERIFY2(poseRect.contains(hintRect), "提示条越出姿态画布边界");
    QVERIFY2(!hintRect.intersects(calibButtonRect) && !hintRect.intersects(recalibRect)
                 && !hintRect.intersects(calibLabelRect),
             "提示行与按钮行重叠");
    QVERIFY2(!recalibRect.intersects(calibButtonRect) && !recalibRect.intersects(calibLabelRect)
                 && !recalibRect.intersects(poseRect),
             "新按钮与既有控件重叠");
    /* 提示行必须完整显示（高度够放下按当前宽度折行的文本）；姿态画布不得被压
     * 到最小尺寸以下，否则说明这一行挤破了 1024×600 的纵向预算。 */
    QVERIFY2(fixture.hintLabel->height() >= fixture.hintLabel->heightForWidth(hintRect.width()),
             "提示行高度不足，文案被裁切");
    QVERIFY2(poseRect.height() >= poseView->minimumHeight(),
             "姿态画布被压到最小高度以下");
    /* b37-c01：基准文案已改成「独占整行 + 单行省略」，heightForWidth(-1) 不再适用；
     * 这里改判「渲染后的文字外框」与相邻关系：
     *  - 与两颗按钮、与卡片下沿都留 ≥4 px；
     *  - 文案是单行（高度不超过 1.5 行）；
     *  - 带 b37Elide 属性（宽度由运行期省略保证，板端字体再宽也只会省略、不会溢出）；
     *  - 中栏面板与轴卡都不超出中央区——否则说明这一行把 1024×600 的纵向预算挤爆了。 */
    QWidget *posePanel = poseView->parentWidget();
    QMainWindow *mainWindow = qobject_cast<QMainWindow *>(window);
    QVERIFY2(mainWindow, "窗口不是 QMainWindow，取不到中央区与状态栏");
    QWidget *centralWidget = mainWindow->centralWidget();
    QStatusBar *statusBarWidget = mainWindow->statusBar();
    const QRect posePanelRect = posePanel ? rectInWindow(posePanel) : QRect();
    const QRect centralRect = centralWidget ? rectInWindow(centralWidget) : QRect();
    const QRect statusBarRect = statusBarWidget ? rectInWindow(statusBarWidget) : QRect();
    qInfo().noquote() << "GEOM_HINT posePanel" << posePanelRect << "central" << centralRect
                      << "statusbar" << statusBarRect
                      << (statusBarWidget && statusBarWidget->isVisible() ? "visible" : "hidden");
    {
        QLabel *base = qobject_cast<QLabel *>(calibLabel);
        QVERIFY(base);
        const QFontMetrics baseMetrics(base->font());
        const int shown = baseMetrics.horizontalAdvance(base->text());
        qInfo().noquote() << "GEOM_HINT TEXT_FIT calibBaseLabel mode="
                          << (base->property("b37Elide").toBool() ? "elide" : "plain")
                          << "shown=" << shown << "shownX1.25=" << qRound(shown * 1.25)
                          << "width=" << calibLabelRect.width();
        QVERIFY2(base->property("b37Elide").toBool(),
                 "基准文案缺少 b37Elide 属性，长句会整段溢出");
        QVERIFY2(!base->wordWrap(), "基准文案不应折行");
        QVERIFY2(shown <= calibLabelRect.width(), "基准文案渲染宽度超过控件宽度");
        const QFontMetrics hintMetrics(fixture.hintLabel->font());
        const QRect hintBox = hintMetrics.boundingRect(
            QRect(0, 0, hintRect.width(), 0), Qt::TextWordWrap, fixture.hintLabel->text());
        qInfo().noquote() << "GEOM_HINT TEXT_FIT stateHintLabel wrap h=" << hintBox.height()
                          << "rectH=" << hintRect.height();
        QVERIFY2(hintBox.height() <= hintRect.height(), "提示行文字外框高于控件，可能被裁切");
    }
    /* v3（b38-c04）版式：这两条整句读数在左卡「系统」区，下面是急停键、左右是
     * 左卡内边距；原来比的是右卡那两颗按钮，已随版式迁移。 */
    QWidget *controlCard = window->findChild<QWidget *>(QStringLiteral("controlCard"));
    QVERIFY(controlCard);
    const QRect controlRect = rectInWindow(controlCard);
    const int gapAbove = emergencyRect.top() - calibLabelRect.bottom() - 1;
    const int gapPanel = controlRect.right() - calibLabelRect.right();
    const int calibLines = qRound(static_cast<double>(calibLabelRect.height())
                                  / qMax(1, calibLabel->fontMetrics().height()));
    qInfo().noquote() << "GEOM_HINT CALIB_GAP gapAbove=" << gapAbove << "gapPanel=" << gapPanel
                      << "lines=" << calibLines;
    QVERIFY2(gapAbove >= 4, "基准文案与急停键之间不足 4 px");
    QVERIFY2(gapPanel >= 4, "基准文案贴住左卡右沿（不足 4 px）");
    QVERIFY2(controlRect.contains(calibLabelRect), "基准文案越出左卡");
    QVERIFY2(calibLines == 1, "基准文案不是单行");
    QVERIFY2(!posePanelRect.isEmpty() && posePanelRect.bottom() < centralRect.bottom(),
             "中栏面板超出中央区：纵向预算被挤爆");
    QVERIFY2(axisRect.bottom() < centralRect.bottom(), "轴卡被挤出中央区");
    /* 可选截图证据：设 S16_SHOT_DIR 时把带提示行的 1024×600 界面存下来。 */
    const QString shotDir = qEnvironmentVariable("S16_SHOT_DIR");
    if (!shotDir.isEmpty()) {
        QVERIFY(window->grab().save(shotDir + QStringLiteral("/ui-recalib-1024x600.png")));
        qInfo().noquote() << "SHOT_SAVED" << shotDir + QStringLiteral("/ui-recalib-1024x600.png");
    }
    qInfo("ASSERT_HINT_LAYOUT_WITH_TEXT PASS");
}

void RecalibTest::hintRowShowsBaseStale()
{
    Fixture fixture;
    QVERIFY(prepare(fixture, false, true));
    /* b36-c08（L3）：提示行现在是状态块，正文前加「【提示】」前缀——断言改看子串，
     * 保留「基准已失效」的语义要求。 */
    QTRY_VERIFY2(fixture.hintLabel->text().contains(QStringLiteral("编码器基准已失效，请先标定零点")),
                 qPrintable(QStringLiteral("基准失效提示缺失：") + fixture.hintLabel->text()));
    QVERIFY2(fixture.hintLabel->text().contains(QStringLiteral("【提示】")),
             qPrintable(QStringLiteral("提示块缺少前缀：") + fixture.hintLabel->text()));
    /* 基准失效时点动仍放行（服务端语义），两个设基准入口必须可用。 */
    QVERIFY(fixture.recalib->isEnabled());
    QVERIFY(fixture.currentCalib->isEnabled());
    qInfo("ASSERT_HINT_BASE_STALE PASS");
}

/* b42-c01：限位提示优先级最高。即使基准失效同时成立，操作员先看到的是
 * 「限位」；限位警告消失后，才回落到基准失效提示——两条都不能互相吞掉。 */
void RecalibTest::hintRowShowsLimitHint()
{
    Fixture fixture;
    fixture.stub.limitHint = QStringLiteral("B 轴在该方向已顶住，请反向退出");
    QVERIFY(prepare(fixture, false, true));
    QTRY_VERIFY2(fixture.hintLabel->text().contains(QStringLiteral("【限位】")),
                 qPrintable(QStringLiteral("限位提示缺失：") + fixture.hintLabel->text()));
    QVERIFY2(fixture.hintLabel->text().contains(QStringLiteral("请反向退出")),
             qPrintable(QStringLiteral("限位提示正文缺失：") + fixture.hintLabel->text()));
    QVERIFY2(!fixture.hintLabel->text().contains(QStringLiteral("基准已失效")),
             qPrintable(QStringLiteral("限位应压过基准失效：") + fixture.hintLabel->text()));
    fixture.stub.limitHint.clear();
    QTRY_VERIFY2(fixture.hintLabel->text().contains(QStringLiteral("编码器基准已失效")),
                 qPrintable(QStringLiteral("限位消失后未回落基准提示：") + fixture.hintLabel->text()));
    qInfo("ASSERT_HINT_LIMIT PASS");
}

void RecalibTest::recalibFailureShowsServerMessage()
{
    Fixture fixture;
    fixture.stub.setBaseOk = false;
    QVERIFY(prepare(fixture));
    QTest::mouseClick(fixture.recalib, Qt::LeftButton);
    QTest::mouseClick(fixture.recalib, Qt::LeftButton);
    QTRY_COMPARE(fixture.stub.count(QStringLiteral("set_base")), 1);
    QTRY_VERIFY2(baseFullText(fixture.baseLabel).contains(fixture.stub.setBaseError),
                 qPrintable(QStringLiteral("失败原因未显示：") + baseFullText(fixture.baseLabel)));
    QTRY_COMPARE(fixture.recalib->text(), QStringLiteral("以默认姿态重标定"));
    qInfo("ASSERT_RECALIB_FAILURE_MESSAGE PASS");
}

QTEST_MAIN(RecalibTest)
#include "test_recalib.moc"