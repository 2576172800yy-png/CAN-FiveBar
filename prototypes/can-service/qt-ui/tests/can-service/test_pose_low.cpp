/* b40-c01 离屏用例：末端压低/不可解时臂形不许整块消失（C-131 修复的验收）。
 *
 * 断言方式是直接扫 QWidget::grab() 出来的像素：
 *  \- 上臂青绿 #107A6E、B 臂蓝 #2D6AA8、末端琥珀 #A8741A 三个规范色都是实心填充，
 *    7 px 描边/5.5 px 圆的内芯不受抗锯齿影响，能按精确 RGB 计数；
 *  \- 有臂形就一定有该色像素，且像素必须落在 plotRect() 之内（不被画布下沿裁掉）。
 * 不接板、不连服务，只用 PoseView 自身。 */
#include <QtTest>

#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
#include <QPixmap>
#include <QRectF>

#include "../../poseview.h"

namespace {

/* 与 1024×600 界面里的姿态画布实测尺寸一致（564×456）。 */
const int kCanvasWidth = 564;
const int kCanvasHeight = 456;

QRgb armARgb() { return qRgb(16, 122, 110); }   // kArmA #107A6E
QRgb armBRgb() { return qRgb(45, 106, 168); }   // kArmB #2D6AA8
QRgb tipRgb() { return qRgb(168, 116, 26); }    // kTip  #A8741A

struct Bounds {
    int count = 0;
    int minX = INT_MAX;
    int minY = INT_MAX;
    int maxX = -1;
    int maxY = -1;
};

Bounds scanColor(const QImage &image, QRgb target)
{
    Bounds bounds;
    for (int y = 0; y < image.height(); ++y) {
        for (int x = 0; x < image.width(); ++x) {
            if (image.pixel(x, y) == target) {
                ++bounds.count;
                bounds.minX = qMin(bounds.minX, x);
                bounds.minY = qMin(bounds.minY, y);
                bounds.maxX = qMax(bounds.maxX, x);
                bounds.maxY = qMax(bounds.maxY, y);
            }
        }
    }
    return bounds;
}

/* 必须整体在画布内：允许 1 px 抗锯齿误差。 */
void verifyInsidePlot(const Bounds &bounds, const QRectF &plot, const QString &what)
{
    QVERIFY2(bounds.count > 0, qPrintable(what + QStringLiteral(" 一个像素都没有 —— 臂形被整块吞了")));
    QVERIFY2(bounds.minX >= plot.left() - 1 && bounds.maxX <= plot.right() + 1,
             qPrintable(QStringLiteral("%1 横向越出画布：[%2,%3] vs plot[%4,%5]")
                            .arg(what).arg(bounds.minX).arg(bounds.maxX)
                            .arg(plot.left()).arg(plot.right())));
    QVERIFY2(bounds.minY >= plot.top() - 1 && bounds.maxY <= plot.bottom() + 1,
             qPrintable(QStringLiteral("%1 纵向越出画布：[%2,%3] vs plot[%4,%5]")
                            .arg(what).arg(bounds.minY).arg(bounds.maxY)
                            .arg(plot.top()).arg(plot.bottom())));
}

} // namespace

class PoseLowTest : public QObject
{
    Q_OBJECT

private slots:
    void init();
    void cleanup();

    void regularVShapeDrawsFullPose();
    void lowestReachableTipInsideCanvas();
    void lowestElbowVisibleWithoutExpansion();
    void armsDownDeepTipInsideCanvas();
    void coincidentElbowsStillDrawUpperArms();
    void sixteenCmElbowsStillDrawUpperArms();
    void spreadUnreachablePromptAndUpperArms();
    void noReadbackShowsPromptWithoutArms();

private:
    void applyPose(double angleA, double angleB, bool reachable, bool hasTip,
                   double tipX, double tipY);
    QImage grab();
    QRectF plot() const { return m_view.plotRect(); }

    PoseView m_view;
};

void PoseLowTest::init()
{
    m_view.resize(kCanvasWidth, kCanvasHeight);
    m_view.show();
    QTest::qWait(30);
}

void PoseLowTest::cleanup()
{
    m_view.clearPose();
    m_view.hide();
}

void PoseLowTest::applyPose(double angleA, double angleB, bool reachable, bool hasTip,
                            double tipX, double tipY)
{
    QJsonObject pose;
    pose.insert(QStringLiteral("link_deg"), QJsonArray{angleA, angleB});
    pose.insert(QStringLiteral("reachable"), reachable);
    if (hasTip)
        pose.insert(QStringLiteral("tip_cm"), QJsonArray{tipX, tipY});
    else
        pose.insert(QStringLiteral("tip_cm"), QJsonValue(QJsonValue::Null));
    m_view.setPoseObject(pose);
    QTest::qWait(20);
}

QImage PoseLowTest::grab()
{
    const QPixmap shot = m_view.grab();
    return shot.toImage().convertToFormat(QImage::Format_ARGB32);
}

/* 常规 V 形（默认姿态量级）：两臂＋末端完整。守住「没把正常位形改坏」。 */
void PoseLowTest::regularVShapeDrawsFullPose()
{
    applyPose(120.0, 60.0, true, true, 0.0, 7.07);
    QVERIFY(m_view.hasPose());
    QVERIFY2(m_view.statusText().isEmpty(), "可解位形不该出现提示牌");
    const QImage image = grab();
    const QRectF area = plot();
    verifyInsidePlot(scanColor(image, armARgb()), area, QStringLiteral("A 臂"));
    verifyInsidePlot(scanColor(image, armBRgb()), area, QStringLiteral("B 臂"));
    verifyInsidePlot(scanColor(image, tipRgb()), area, QStringLiteral("末端"));
    qInfo() << "ASSERT_REGULAR_V PASS"
            << "plot" << area;
}

/* 可解最低末端 A=−140°,B=−45° → tip=(−0.10,−1.84)：末端必须画在画布内。 */
void PoseLowTest::lowestReachableTipInsideCanvas()
{
    applyPose(-140.0, -45.0, true, true, -0.10, -1.84);
    QVERIFY(m_view.hasPose());
    const QImage image = grab();
    const QRectF area = plot();
    const Bounds arms = scanColor(image, armARgb());
    verifyInsidePlot(arms, area, QStringLiteral("A 臂（可解最低位形）"));
    verifyInsidePlot(scanColor(image, tipRgb()), area, QStringLiteral("末端（y=−1.84）"));
    qInfo() << "ASSERT_LOWEST_REACHABLE PASS" << "armA_pixels" << arms.count;
}

/* 肘点最低 y=−4（A=−90°,B=−45°）：静态窗口下沿已扩到 −4.5，肘关节必须还在画布内。
 * 用一个无扩张的位形（末端 y≈+0.96 在窗口内）单独守这条。 */
void PoseLowTest::lowestElbowVisibleWithoutExpansion()
{
    applyPose(-90.0, -45.0, true, true, 0.94, 0.96);
    const QImage image = grab();
    const QRectF area = plot();
    /* 静态窗口（−11.8,−4.5,23.6,16.3）下的坐标换算，与 PoseView 同式。 */
    const double staticWidth = 23.6;
    const double staticHeight = 16.3;
    const double worldCenterY = 3.65;
    const double scale = qMin(area.width() / staticWidth, area.height() / staticHeight);
    const double screenX = area.center().x() + (-4.0 - 0.0) * scale;
    const double screenY = area.center().y() - (-4.0 - worldCenterY) * scale;
    QVERIFY2(screenY <= area.bottom(), "静态窗口没扩到 −4.5：肘点仍在画布下沿外");
    const int x = qRound(screenX);
    const int y = qRound(screenY);
    /* 关节中心是白芯（同色描边 + 画布底色填充），所以取肘点邻域找 A 臂同色像素。 */
    bool elbowDrawn = false;
    for (int dy = -7; dy <= 7 && !elbowDrawn; ++dy)
        for (int dx = -7; dx <= 7 && !elbowDrawn; ++dx)
            if (image.pixel(x + dx, y + dy) == armARgb()) elbowDrawn = true;
    QVERIFY2(elbowDrawn,
             qPrintable(QStringLiteral("最低肘点 (%1,%2) 邻域不是 A 臂色，臂形被下沿裁掉").arg(x).arg(y)));
    qInfo() << "ASSERT_LOWEST_ELBOW PASS" << "elbow_screen" << x << y;
}

/* 双臂朝下 y≈−9.7（理论下分支末端）：窗口按位形扩张后末端仍要画在画布内。 */
void PoseLowTest::armsDownDeepTipInsideCanvas()
{
    applyPose(-90.0, -90.0, true, true, 0.0, -9.744);
    QVERIFY(m_view.hasPose());
    const QImage image = grab();
    const QRectF area = plot();
    verifyInsidePlot(scanColor(image, armARgb()), area, QStringLiteral("A 臂（双臂朝下）"));
    verifyInsidePlot(scanColor(image, armBRgb()), area, QStringLiteral("B 臂（双臂朝下）"));
    verifyInsidePlot(scanColor(image, tipRgb()), area, QStringLiteral("末端（y=−9.74）"));
    qInfo() << "ASSERT_ARMS_DOWN_DEEP_TIP PASS" << "plot" << area;
}

/* A=0°,B=180°：两肘重合于 (0,0)，正解奇异 → 仍须画出两段上臂并给提示。 */
void PoseLowTest::coincidentElbowsStillDrawUpperArms()
{
    applyPose(0.0, 180.0, false, false, 0.0, 0.0);
    QVERIFY(!m_view.hasPose());
    QCOMPARE(m_view.statusText(), QStringLiteral("末端不可解：两轴角度差过大"));
    const QImage image = grab();
    const QRectF area = plot();
    verifyInsidePlot(scanColor(image, armARgb()), area, QStringLiteral("A 上臂（两肘重合）"));
    verifyInsidePlot(scanColor(image, armBRgb()), area, QStringLiteral("B 上臂（两肘重合）"));
    QCOMPARE(scanColor(image, tipRgb()).count, 0);
    qInfo() << "ASSERT_COINCIDENT_ELBOWS PASS";
}

/* A=180°,B=0°：两肘间距 16 cm > 前臂 2×7 cm，正解无解 → 同上。 */
void PoseLowTest::sixteenCmElbowsStillDrawUpperArms()
{
    applyPose(180.0, 0.0, false, false, 0.0, 0.0);
    QVERIFY(!m_view.hasPose());
    QCOMPARE(m_view.statusText(), QStringLiteral("末端不可解：两轴角度差过大"));
    const QImage image = grab();
    const QRectF area = plot();
    const Bounds armsA = scanColor(image, armARgb());
    const Bounds armsB = scanColor(image, armBRgb());
    verifyInsidePlot(armsA, area, QStringLiteral("A 上臂（两肘 16 cm）"));
    verifyInsidePlot(armsB, area, QStringLiteral("B 上臂（两肘 16 cm）"));
    /* 16 cm 展开：上臂水平躺在两基座外侧，必须一直画到 x=±8 cm。 */
    QVERIFY2(armsA.minX < area.center().x() - 40 && armsB.maxX > area.center().x() + 40,
             "两肘 16 cm 位形只画了半截上臂");
    QCOMPARE(scanColor(image, tipRgb()).count, 0);
    qInfo() << "ASSERT_16CM_ELBOWS PASS" << "armA_x" << armsA.minX << "armB_x" << armsB.maxX;
}

/* 业主报的原始位形（末端压低＝角度差拉大）A=−150°,B=−10°：修前整块空白，修后
 * 上臂在场＋画布内提示。 */
void PoseLowTest::spreadUnreachablePromptAndUpperArms()
{
    applyPose(-150.0, -10.0, false, false, 0.0, 0.0);
    QVERIFY(!m_view.hasPose());
    QCOMPARE(m_view.statusText(), QStringLiteral("末端不可解：两轴角度差过大"));
    const QImage image = grab();
    const QRectF area = plot();
    verifyInsidePlot(scanColor(image, armARgb()), area, QStringLiteral("A 上臂（压低不可解）"));
    verifyInsidePlot(scanColor(image, armBRgb()), area, QStringLiteral("B 上臂（压低不可解）"));
    QCOMPARE(scanColor(image, tipRgb()).count, 0);
    qInfo() << "ASSERT_SPREAD_UNREACHABLE PASS";
}

/* 无回读：只留「无姿态回读」，不许有臂色像素（不猜位形）。 */
void PoseLowTest::noReadbackShowsPromptWithoutArms()
{
    m_view.clearPose();
    QTest::qWait(20);
    QCOMPARE(m_view.statusText(), QStringLiteral("无姿态回读"));
    QVERIFY(!m_view.hasPose());
    const QImage image = grab();
    QCOMPARE(scanColor(image, armARgb()).count, 0);
    QCOMPARE(scanColor(image, armBRgb()).count, 0);
    QCOMPARE(scanColor(image, tipRgb()).count, 0);
    qInfo() << "ASSERT_NO_READBACK PASS";
}

QTEST_MAIN(PoseLowTest)
#include "test_pose_low.moc"