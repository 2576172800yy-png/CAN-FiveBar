#include "trendwidget.h"

#include <QPainter>
#include <QTimer>
#include <QtMath>

TrendWidget::TrendWidget(QWidget *parent) : QWidget(parent), m_updateTimer(new QTimer(this))
{
    setFixedHeight(120);
    setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    setAttribute(Qt::WA_OpaquePaintEvent);
    m_updateTimer->setSingleShot(true);
    m_updateTimer->setTimerType(Qt::PreciseTimer);
    connect(m_updateTimer, &QTimer::timeout, this, &TrendWidget::scheduleUpdate);
}

void TrendWidget::scheduleUpdate()
{
    if (!m_dirty) return;
    const qint64 elapsed = m_lastUpdate.isValid() ? m_lastUpdate.elapsed() : 500;
    if (elapsed < 500) {
        m_updateTimer->start(static_cast<int>(500 - elapsed));
        return;
    }
    m_updateTimer->stop();
    m_lastUpdate.restart();
    m_dirty = false;
    emit updateRequested();
    update();
}

void TrendWidget::addSample(double positionDegrees, double speedRpm)
{
    m_position.append(positionDegrees);
    m_speed.append(speedRpm);
    const int maximumSamples = 120;
    while (m_position.size() > maximumSamples)
        m_position.removeFirst();
    while (m_speed.size() > maximumSamples)
        m_speed.removeFirst();
    m_dirty = true;
    scheduleUpdate();
}

void TrendWidget::clearSamples()
{
    if (m_position.isEmpty()) return;
    m_position.clear();
    m_speed.clear();
    m_dirty = true;
    scheduleUpdate();
}

void TrendWidget::paintEvent(QPaintEvent *)
{
    QPainter painter(this);
    painter.setClipRect(rect());
    painter.fillRect(rect(), QColor("#111a26"));

    const QRectF plot = QRectF(rect()).adjusted(48, 24, -18, -30);
    painter.setPen(QColor("#263747"));
    for (int i = 0; i <= 4; ++i) {
        const qreal y = plot.top() + plot.height() * i / 4.0;
        painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
    }
    for (int i = 0; i <= 5; ++i) {
        const qreal x = plot.left() + plot.width() * i / 5.0;
        painter.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()));
    }

    painter.setPen(QColor("#dce7f2"));
    painter.drawText(QRectF(10, 2, width() - 20, 18), Qt::AlignLeft,
                     QStringLiteral("位置 / 角度趋势"));
    painter.setPen(QColor("#36c8a0"));
    painter.drawText(QRectF(10, 2, width() - 20, 18), Qt::AlignRight,
                     QStringLiteral("位置  青绿     速度  琥珀"));
    painter.setPen(QColor("#8796a8"));
    painter.drawText(QRectF(2, plot.top(), 42, 18), Qt::AlignRight,
                     QStringLiteral("180°"));
    painter.drawText(QRectF(2, plot.center().y() - 9, 42, 18), Qt::AlignRight,
                     QStringLiteral("0°"));
    painter.drawText(QRectF(2, plot.bottom() - 18, 42, 18), Qt::AlignRight,
                     QStringLiteral("-180°"));
    painter.drawText(QRectF(plot.left(), plot.bottom() + 5, plot.width(), 18),
                     Qt::AlignHCenter, QStringLiteral("最近 12 秒"));

    if (m_position.size() < 2)
        return;
    QPolygonF positionLine;
    QPolygonF speedLine;
    for (int i = 0; i < m_position.size(); ++i) {
        const qreal x = plot.left() + plot.width() * (120 - m_position.size() + i) / 119.0;
        const double pos = qBound(-180.0, m_position.at(i), 180.0);
        const double speed = qBound(-120.0, m_speed.at(i), 120.0);
        positionLine << QPointF(x, plot.center().y() - pos / 360.0 * plot.height());
        speedLine << QPointF(x, plot.center().y() - speed / 240.0 * plot.height());
    }
    painter.setPen(QPen(QColor("#36c8a0"), 2));
    painter.drawPolyline(positionLine);
    painter.setPen(QPen(QColor("#ffb454"), 2));
    painter.drawPolyline(speedLine);
}
