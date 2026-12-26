/* b38-c04（v3 P1 布局骨架）：几何断言的测试入口。
 *
 * 断言本身只有一份实现——MainWindow::runGeometryAudit()。启动钩子
 * JOINT_UI_GEOMETRY=1 与这个用例调的是同一个函数、看的是同一个返回值，
 * 所以「截图好看」和「断言通过」不会各说一套。
 *
 * 三态截图：设 S16_UI_PREVIEW=result / pose（可叠加 S16_DEMO_MODE=1）后再跑这个
 * 用例，或直接用 qt-motor 主程序加 S16_UI_SHOT=<png> 离屏抓图；两者都不连 TCP
 * 服务、不接板，命令见 evidence/ui-v3-p1-20261121/REPRO.md。
 */
#include <QtTest>
#include <QApplication>
#include <QWidget>

#include "../../mainwindow.h"

class UiP1Test : public QObject
{
    Q_OBJECT
private slots:
    void layoutAudit();
    void captureState();
};

void UiP1Test::layoutAudit()
{
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    /* offscreen 平台没有真正的窗口暴露事件，用 processEvents + 小等待让布局、
     * 浮层几何和字体落位跑完；断言函数自己会再排一次浮层几何。 */
    QCoreApplication::processEvents();
    QTest::qWait(400);
    QCoreApplication::processEvents();

    QCOMPARE(window.width(), 1024);
    QCOMPARE(window.height(), 600);
    QVERIFY2(window.runGeometryAudit(),
             "GEOM_* 断言未全部通过：逐条期望/实测已打印在 qInfo（GEOM_ASSERT FAILURES n）");
    qInfo("ASSERT_UI_P1_LAYOUT PASS");
}

void UiP1Test::captureState()
{
    const QString path = qEnvironmentVariable("S16_SHOT_PATH");
    if (path.isEmpty()) {
        QSKIP("未设置 S16_SHOT_PATH：截图用例只在证据轮运行");
    }
    MainWindow window;
    window.resize(1024, 600);
    window.show();
    QCoreApplication::processEvents();
    QTest::qWait(400);
    QCoreApplication::processEvents();

    const QPixmap frame = window.grab();
    QCOMPARE(frame.size(), QSize(1024, 600));
    QVERIFY2(frame.save(path), qPrintable(QStringLiteral("截图写盘失败：") + path));
    qInfo().noquote() << "SHOT_SAVED" << path << frame.width() << "x" << frame.height();
}

QTEST_MAIN(UiP1Test)
#include "test_ui_p1.moc"