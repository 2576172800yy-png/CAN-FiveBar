#include "poseview.h"

#include <QJsonArray>
#include <QLineF>
#include <QPaintEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QtMath>

namespace {

/* 与 can-linux/canlink/shape_plan.py 的 GEOMETRY 一致：基座间距 8 cm、
 * 上臂 4 cm、前臂 7 cm；基座位于 (±spacing/2, 0)，y 轴向上。 */
const double kSpacing = 8.0;
const double kUpper = 4.0;
const double kFore = 7.0;
const int kMaxTrail = 200;
/* b40-c01：位形把窗口撑开时，几何点与实际绘制区之间至少留这么多厘米。 */
const double kPoseMargin = 0.6;

/* v3 P2（b38-c05）浅色规范色值，与 docs/UI重构方案_v3_2026-11-21.md §零 同一套。 */
const char *kCanvasBg = "#FFFDF9";
const char *kGridMinor = "#F1EBDF";
const char *kGridMajor = "#ECE4D6";
const char *kAxisLine = "#D6CAB6";
const char *kAxisText = "#B3A794";
const char *kBaseFill = "#C9BCA6";
const char *kBaseStroke = "#8A7E6E";
const char *kBaseText = "#6B6054";
const char *kArmA = "#107A6E";
const char *kArmB = "#2D6AA8";
const char *kTip = "#A8741A";

double finiteValue(const QJsonValue &value, bool *ok)
{
    if (!value.isDouble()) { *ok = false; return 0.0; }
    const double number = value.toDouble();
    *ok = qIsFinite(number);
    return number;
}

bool readPair(const QJsonValue &value, double *first, double *second)
{
    const QJsonArray pair = value.toArray();
    if (pair.size() != 2) return false;
    bool okFirst = false, okSecond = false;
    *first = finiteValue(pair.at(0), &okFirst);
    *second = finiteValue(pair.at(1), &okSecond);
    return okFirst && okSecond;
}

} // namespace

PoseView::PoseView(QWidget *parent) : QWidget(parent)
{
    setObjectName(QStringLiteral("poseView"));
    setMinimumSize(240, 150);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    /* b40-c01（C-131）：下沿由 −3.0 扩到 −4.5，覆盖两臂朝下时最低 −4 cm 的肘点；
     * 其余三边保持 v3 定稿的取景（x ±11.8、y 顶 11.8），常规位形观感不变。 */
    m_worldRect = QRectF(-11.8, -4.5, 23.6, 16.3);
    m_viewRect = m_worldRect;
    m_worldCenter = m_worldRect.center();
}

void PoseView::setPoseObject(const QJsonObject &pose)
{
    double angleA = 0.0, angleB = 0.0;
    bool hasLink = readPair(pose.value(QStringLiteral("link_deg")), &angleA, &angleB);
    const bool reachable = pose.value(QStringLiteral("reachable")).toBool(false);
    double tipX = 0.0, tipY = 0.0;
    /* tip_cm 的 null 是“不可解”的信号，readPair 会拒绝非数组值。 */
    const bool hasTip = readPair(pose.value(QStringLiteral("tip_cm")), &tipX, &tipY);

    const bool changed = hasLink != m_valid || reachable != m_reachable || hasTip != m_hasTip
                         || (hasLink && (angleA != m_angleA || angleB != m_angleB))
                         || (hasTip && (tipX != m_tipX || tipY != m_tipY));
    m_valid = hasLink;
    m_reachable = reachable;
    m_hasTip = hasTip;
    m_angleA = angleA;
    m_angleB = angleB;
    m_tipX = tipX;
    m_tipY = tipY;

    if (m_valid && m_reachable && m_hasTip) {
        const QPointF point(tipX, tipY);
        if (m_trail.isEmpty() || QLineF(m_trail.last(), point).length() > 0.05) {
            m_trail.append(point);
            while (m_trail.size() > kMaxTrail) m_trail.removeFirst();
        }
    } else {
        m_trail.clear();
    }
    if (changed) update();
}

void PoseView::clearPose()
{
    const bool hadState = m_valid || m_reachable || m_hasTip || !m_trail.isEmpty();
    m_valid = false;
    m_reachable = false;
    m_hasTip = false;
    m_trail.clear();
    if (hadState) update();
}

QString PoseView::statusText() const
{
    if (!m_valid) return QStringLiteral("无姿态回读");
    if (!m_reachable || !m_hasTip) return QStringLiteral("末端不可解：两轴角度差过大");
    return QString();
}

QPointF PoseView::worldToScreen(const QPointF &world) const
{
    return QPointF(m_screenCenter.x() + (world.x() - m_worldCenter.x()) * m_scale,
                   m_screenCenter.y() - (world.y() - m_worldCenter.y()) * m_scale);
}

/* 静态窗口保证「两基座＋最低肘点（y=−4）」总是可见；当位形的肘点或末端跑到窗口
 * 外面（例如全展开的不可解位形、理论下分支末端 y≈−9.7）时，按需向外扩到刚好看得
 * 见，并留 kPoseMargin。常规位形不会触发扩张，画面与 v3 定稿一致。 */
QRectF PoseView::viewWorldRect() const
{
    QRectF view = m_worldRect;
    if (!m_valid) return view;

    /* 位形几何点：两肘必有，末端仅在可解时算。 */
    QPointF points[3];
    int count = 0;
    const double radA = qDegreesToRadians(m_angleA);
    const double radB = qDegreesToRadians(m_angleB);
    points[count++] = QPointF(-kSpacing / 2.0 + kUpper * qCos(radA), kUpper * qSin(radA));
    points[count++] = QPointF(kSpacing / 2.0 + kUpper * qCos(radB), kUpper * qSin(radB));
    if (m_reachable && m_hasTip) points[count++] = QPointF(m_tipX, m_tipY);

    double minX = points[0].x(), maxX = points[0].x();
    double minY = points[0].y(), maxY = points[0].y();
    for (int i = 1; i < count; ++i) {
        minX = qMin(minX, points[i].x());
        maxX = qMax(maxX, points[i].x());
        minY = qMin(minY, points[i].y());
        maxY = qMax(maxY, points[i].y());
    }

    view.setLeft(qMin(m_worldRect.left(), minX - kPoseMargin));
    view.setRight(qMax(m_worldRect.right(), maxX + kPoseMargin));
    view.setTop(qMin(m_worldRect.top(), minY - kPoseMargin));
    view.setBottom(qMax(m_worldRect.bottom(), maxY + kPoseMargin));
    return view;
}

void PoseView::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);

    /* v3 P2（b38-c05）：读数改成贴边胶囊（高 48），浮层占的顶部从 88 降到 66，
     * 画布有效高度因此多出 22 px；底部 110 仍是提示条 + 两颗「详情」键。 */
    const QRectF full = rect();
    const QRectF plot = full.adjusted(12, 66, -12, -110);
    m_plotRect = plot;
    m_viewRect = viewWorldRect();
    m_scale = qMin(plot.width() / m_viewRect.width(), plot.height() / m_viewRect.height());
    m_screenCenter = plot.center();
    m_worldCenter = m_viewRect.center();

    painter.fillRect(full, QColor(QLatin1String(kCanvasBg)));

    paintGrid(painter, plot);
    paintAxes(painter, plot);
    paintBases(painter);

    /* b40-c01（C-131）：只要有 link_deg 就把两段上臂画出来——上臂只由轴角度决定，
     * 不依赖正解；前臂与末端只在可解时补。这样「末端压低进不可解区」时不再是整块
     * 空白，操作员至少能看到两条臂张到哪儿。 */
    if (m_valid) paintArms(painter, m_reachable && m_hasTip);
    if (!m_valid || !m_reachable || !m_hasTip) paintPlaceholder(painter);
    paintBaseLabels(painter);
}

/* 网格两层：每 1 cm 一层浅线，每 2 cm 一层略深的主线（§三·五 的「网格与坐标轴
 * 层级」）。画在 plot 范围内，越界部分裁掉，不压到浮层。 */
void PoseView::paintGrid(QPainter &painter, const QRectF &plot)
{
    painter.save();
    painter.setClipRect(plot);

    const int left = qCeil(m_viewRect.left());
    const int right = qFloor(m_viewRect.right());
    const int bottom = qCeil(m_viewRect.top());
    const int top = qFloor(m_viewRect.bottom());
    for (int x = left; x <= right; ++x) {
        painter.setPen(QPen(QColor(QLatin1String(x % 2 == 0 ? kGridMajor : kGridMinor)), 1));
        painter.drawLine(worldToScreen(QPointF(x, m_viewRect.top())),
                         worldToScreen(QPointF(x, m_viewRect.bottom())));
    }
    for (int y = bottom; y <= top; ++y) {
        painter.setPen(QPen(QColor(QLatin1String(y % 2 == 0 ? kGridMajor : kGridMinor)), 1));
        painter.drawLine(worldToScreen(QPointF(m_viewRect.left(), y)),
                         worldToScreen(QPointF(m_viewRect.right(), y)));
    }
    painter.restore();
}

/* 静态坐标轴：x 轴（y=0，向右箭头）、y 轴（x=0，向上箭头）＋ 每 2 cm 的刻度数字。
 * 没有姿态回读时也照画——§二·五-1 明确要求静态底图元素不能因为没数据就整块空白。 */
void PoseView::paintAxes(QPainter &painter, const QRectF &plot)
{
    painter.save();
    painter.setClipRect(plot);
    QFont axisFont = painter.font();
    axisFont.setPixelSize(11);
    axisFont.setBold(false);
    painter.setFont(axisFont);

    const QPointF origin = worldToScreen(QPointF(0.0, 0.0));
    const QPointF xEnd = worldToScreen(QPointF(m_viewRect.right(), 0.0));
    const QPointF yEnd = worldToScreen(QPointF(0.0, m_viewRect.bottom()));

    painter.setPen(QPen(QColor(QLatin1String(kAxisLine)), 2));
    painter.drawLine(worldToScreen(QPointF(m_viewRect.left(), 0.0)), xEnd);
    painter.drawLine(worldToScreen(QPointF(0.0, m_viewRect.top())), yEnd);

    /* 箭头（实心小三角）：x 轴向右、y 轴向上。 */
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(QLatin1String(kAxisLine)));
    QPolygonF xArrow;
    xArrow << xEnd << QPointF(xEnd.x() - 9, xEnd.y() - 5) << QPointF(xEnd.x() - 9, xEnd.y() + 5);
    painter.drawPolygon(xArrow);
    QPolygonF yArrow;
    yArrow << yEnd << QPointF(yEnd.x() - 5, yEnd.y() + 9) << QPointF(yEnd.x() + 5, yEnd.y() + 9);
    painter.drawPolygon(yArrow);

    /* 刻度数字只标偶数厘米（1024 宽下再密就看不清）。标签贴画布边缘而不是贴着
     * 中间那条轴：贴轴会与臂形、占位提示、末端轨迹互相压字；贴边是图表常规做法，
     * 中心只留十字轴线与箭头。b40-c01：y 轴负半区（肘点到 −4.5）也要标，
     * 否则低位位形下面的刻度是空的。 */
    painter.setPen(QColor(QLatin1String(kAxisText)));
    const QFontMetricsF metrics(axisFont);
    const int xStart = 2 * qCeil(m_viewRect.left() / 2.0);
    for (int x = xStart; x <= qFloor(m_viewRect.right()); x += 2) {
        if (x == 0) continue;
        const QPointF p = worldToScreen(QPointF(x, 0.0));
        const QString text = QString::number(x);
        painter.drawText(QPointF(p.x() - metrics.width(text) / 2.0, plot.bottom() - 5), text);
    }
    const int yStart = 2 * qCeil(m_viewRect.top() / 2.0);
    for (int y = yStart; y <= qFloor(m_viewRect.bottom()); y += 2) {
        if (y == 0) continue;
        const QPointF p = worldToScreen(QPointF(0.0, y));
        const QString text = QString::number(y);
        painter.drawText(QPointF(plot.left() + 4, p.y() + 4), text);
    }
    /* 单位：横轴右端、纵轴上端各一个 cm。 */
    painter.drawText(QPointF(xEnd.x() - 10, origin.y() + 14), QStringLiteral("cm"));
    painter.drawText(QPointF(origin.x() + 8, yEnd.y() + 14), QStringLiteral("cm"));
    painter.restore();
}

/* 基座：静态元素，始终画（含「A 基座 / B 基座」标注），与是否有回读无关。 */
void PoseView::paintBases(QPainter &painter)
{
    painter.save();
    painter.setClipRect(m_plotRect);
    const QPointF baseA = worldToScreen(QPointF(-kSpacing / 2.0, 0.0));
    const QPointF baseB = worldToScreen(QPointF(kSpacing / 2.0, 0.0));

    painter.setPen(QPen(QColor(QLatin1String(kBaseStroke)), 2));
    painter.setBrush(QColor(QLatin1String(kBaseFill)));
    painter.drawEllipse(baseA, 5.5, 5.5);
    painter.drawEllipse(baseB, 5.5, 5.5);

    painter.restore();
}

/* 基座标注单独一步、在臂形之后画：A 臂常常正好从「A 基座」四个字上跨过去，
 * 先画标注会被臂盖掉一半。 */
void PoseView::paintBaseLabels(QPainter &painter)
{
    painter.save();
    painter.setClipRect(m_plotRect);
    const QPointF baseA = worldToScreen(QPointF(-kSpacing / 2.0, 0.0));
    const QPointF baseB = worldToScreen(QPointF(kSpacing / 2.0, 0.0));
    QFont baseFont = painter.font();
    baseFont.setPixelSize(12);
    baseFont.setBold(true);
    painter.setFont(baseFont);
    painter.setPen(QColor(QLatin1String(kBaseText)));
    /* 标注画在轴上方：轴下方是刻度数字的地盘，两者叠在一起会互相糊掉。 */
    painter.drawText(QPointF(baseA.x() - 16, baseA.y() - 12), QStringLiteral("A 基座"));
    painter.drawText(QPointF(baseB.x() + 2, baseB.y() - 12), QStringLiteral("B 基座"));
    painter.restore();
}

void PoseView::paintPlaceholder(QPainter &painter)
{
    const QString text = statusText();
    if (text.isEmpty()) return;
    painter.save();
    painter.setClipRect(m_plotRect);
    /* 无回读/不可解时只在画布左下角放一枚小提示牌：静态底图（网格/轴/刻度/基座）
     * 照常在场，不用一大块白底把网格挖个洞，也不与中间那条 y 轴叠字。 */
    const QRectF area = m_plotRect.isValid() && !m_plotRect.isEmpty() ? m_plotRect : rect();
    QFont small = painter.font();
    small.setPixelSize(12);
    small.setBold(false);
    painter.setFont(small);
    const QFontMetricsF metrics(small);
    const QRectF pill(area.left() + 14, area.bottom() - metrics.height() - 24,
                      metrics.width(text) + 20, metrics.height() + 12);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(255, 253, 249, 236));
    painter.drawRoundedRect(pill, 11, 11);
    painter.setPen(QColor(QStringLiteral("#8A7E6E")));
    painter.drawText(pill, Qt::AlignCenter, text);
    painter.restore();
}

void PoseView::paintArms(QPainter &painter, bool full)
{
    painter.save();
    painter.setClipRect(m_plotRect);
    const QPointF baseA = worldToScreen(QPointF(-kSpacing / 2.0, 0.0));
    const QPointF baseB = worldToScreen(QPointF(kSpacing / 2.0, 0.0));
    const double radA = qDegreesToRadians(m_angleA);
    const double radB = qDegreesToRadians(m_angleB);
    const QPointF elbowA = worldToScreen(QPointF(-kSpacing / 2.0 + kUpper * qCos(radA),
                                                 kUpper * qSin(radA)));
    const QPointF elbowB = worldToScreen(QPointF(kSpacing / 2.0 + kUpper * qCos(radB),
                                                 kUpper * qSin(radB)));
    const QPointF tip = worldToScreen(QPointF(m_tipX, m_tipY));

    /* 末端轨迹：越早越淡（青色同族，浅底上仍看得见）。 */
    if (full) {
        for (int i = 0; i < m_trail.size(); ++i) {
            const QPointF point = worldToScreen(m_trail.at(i));
            const int alpha = 30 + 120 * i / qMax(1, m_trail.size() - 1);
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(16, 122, 110, alpha));
            painter.drawEllipse(point, 1.7, 1.7);
        }
    }

    painter.setBrush(Qt::NoBrush);
    /* A 臂青绿、B 臂蓝——与顶部胶囊读数的字色一一对应（分色是这一版的重点）。
     * 线宽 7：浅底 + 7 寸屏远看时 5 px 偏细（§三·五「臂形加粗」）。 */
    QPen armPen(QColor(QLatin1String(kArmA)), 7, Qt::SolidLine, Qt::RoundCap);
    painter.setPen(armPen);
    painter.drawLine(baseA, elbowA);
    if (full) painter.drawLine(elbowA, tip);
    armPen.setColor(QColor(QLatin1String(kArmB)));
    painter.setPen(armPen);
    painter.drawLine(baseB, elbowB);
    if (full) painter.drawLine(elbowB, tip);

    /* 关节高亮：青/蓝各画一圈同色描边 + 白芯，末端用琥珀实心点。 */
    auto joint = [&painter](const QPointF &p, const QString &color) {
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(color));
        painter.drawEllipse(p, 7.0, 7.0);
        painter.setBrush(QColor(QLatin1String(kCanvasBg)));
        painter.drawEllipse(p, 3.0, 3.0);
    };
    joint(elbowA, QLatin1String(kArmA));
    joint(elbowB, QLatin1String(kArmB));

    if (full) {
        painter.setPen(QPen(QColor(QLatin1String(kTip)), 2));
        painter.setBrush(QColor(QLatin1String(kTip)));
        painter.drawEllipse(tip, 5.5, 5.5);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(168, 116, 26, 60));
        painter.drawEllipse(tip, 12.0, 12.0);
    }

    /* 末端坐标已由顶部「末端 (cm)」胶囊承担，这里不重复画。 */
    painter.restore();
}