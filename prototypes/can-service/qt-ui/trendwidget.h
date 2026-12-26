#ifndef TRENDWIDGET_H
#define TRENDWIDGET_H

#include <QWidget>
#include <QVector>
#include <QElapsedTimer>

class QTimer;

class TrendWidget : public QWidget
{
    Q_OBJECT
public:
    explicit TrendWidget(QWidget *parent = nullptr);
    void addSample(double positionDegrees, double speedRpm);
    void clearSamples();
    int sampleCount() const { return m_position.size(); }

signals:
    void updateRequested();

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    void scheduleUpdate();
    QVector<double> m_position;
    QVector<double> m_speed;
    QElapsedTimer m_lastUpdate;
    QTimer *m_updateTimer;
    bool m_dirty = false;
};

#endif
