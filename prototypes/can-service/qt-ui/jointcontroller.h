#ifndef JOINTCONTROLLER_H
#define JOINTCONTROLLER_H

#include <QObject>
#include <QThread>
#include <QTimer>
#include <atomic>

class RealJointWorker;

struct JointFeedback
{
    bool connected = false;
    bool feedbackValid = false;
    bool ready = false;
    bool enabled = false;
    bool running = false;
    bool motionFault = false;
    qint32 positionCounts = 0;
    qint32 velocityCountsPerSecond = 0;
    quint16 statusword = 0;
    quint16 errorCode = 0;
    QString modeLabel;
    QString backendLabel;
};

class IJointController : public QObject
{
    Q_OBJECT
public:
    explicit IJointController(QObject *parent = nullptr) : QObject(parent) {}
    virtual void start(qint32 velocityCountsPerSecond) = 0;
    virtual void stop() = 0;
    virtual void emergencyStop() = 0;
    virtual void resetFault() = 0;
    virtual bool isReady() const = 0;

signals:
    void feedbackUpdated(const JointFeedback &feedback);
    void readinessChanged(bool ready, const QString &reason);
};

Q_DECLARE_METATYPE(JointFeedback)

class SimJointController : public IJointController
{
    Q_OBJECT
public:
    explicit SimJointController(QObject *parent = nullptr);
    void start(qint32 velocityCountsPerSecond) override;
    void stop() override;
    void emergencyStop() override;
    void resetFault() override {}
    bool isReady() const override { return true; }

private slots:
    void updateSimulation();

private:
    QTimer m_timer;
    qint32 m_targetVelocity;
    qint32 m_position;
    int m_tick;
};

class RealJointController : public IJointController
{
    Q_OBJECT
public:
    explicit RealJointController(QObject *parent = nullptr);
    ~RealJointController() override;
    void start(qint32 velocityCountsPerSecond) override;
    void stop() override;
    void emergencyStop() override;
    void resetFault() override;
    bool isReady() const override { return m_ready.load(); }
    bool isConnected() const { return m_connected.load(); }
    void activate();
    void deactivate();

signals:
    void commandRequested(qint32 velocityCountsPerSecond, bool run);
    void faultResetRequested();
    void activationRequested();
    void deactivationRequested();

private:
    QThread m_workerThread;
    QTimer m_commandLeaseTimer;
    RealJointWorker *m_worker;
    std::atomic_bool m_ready;
    std::atomic_bool m_connected;
    qint32 m_activeVelocityCountsPerSecond;
};

#endif
