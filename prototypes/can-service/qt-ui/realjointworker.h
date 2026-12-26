#ifndef REALJOINTWORKER_H
#define REALJOINTWORKER_H

#include "jointcontroller.h"
#include "joint_master.h"

#include <QObject>
#include <QElapsedTimer>
#include <QTimer>

class RealJointWorker : public QObject
{
    Q_OBJECT
public:
    explicit RealJointWorker(QObject *parent = nullptr);

public slots:
    void activate();
    void deactivate();
    void setCommand(qint32 velocityCountsPerSecond, bool run);
    void requestFaultReset();
    void shutdown();

signals:
    void feedbackUpdated(const JointFeedback &feedback);
    void readinessChanged(bool ready, const QString &reason);

private slots:
    void processCycle();

private:
    void publishSnapshot(const JointMasterSnapshot &snapshot);
    void publishUnavailable(const QString &reason);

    JointMaster *m_master;
    QTimer *m_timer;
    QElapsedTimer m_clock;
    qint64 m_lastCommandMs;
    qint32 m_velocityCountsPerSecond;
    bool m_requestRun;
    bool m_faultResetPending;
    bool m_active;
    bool m_lastReady;
    QString m_lastReason;
};

#endif
