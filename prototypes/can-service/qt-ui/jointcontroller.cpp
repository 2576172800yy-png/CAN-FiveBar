#include "jointcontroller.h"
#if defined(Q_OS_LINUX) && !defined(CAN_SERVICE_BACKEND)
#include "realjointworker.h"
#endif

#include <QMetaObject>
#include <QThread>
#include <QtGlobal>

SimJointController::SimJointController(QObject *parent)
    : IJointController(parent), m_targetVelocity(0), m_position(0), m_tick(0)
{
    m_timer.setInterval(100);
    connect(&m_timer, &QTimer::timeout, this, &SimJointController::updateSimulation);
    m_timer.start();
}

void SimJointController::start(qint32 velocityCountsPerSecond)
{
    m_targetVelocity = qBound(-20000, velocityCountsPerSecond, 20000);
    updateSimulation();
}

void SimJointController::stop()
{
    m_targetVelocity = 0;
    updateSimulation();
}

void SimJointController::emergencyStop()
{
    stop();
}

void SimJointController::updateSimulation()
{
    if (m_targetVelocity != 0) {
        m_position += m_targetVelocity / 10;
        if (m_position > 100000 || m_position < -100000)
            m_position = 0;
    }
    ++m_tick;

    JointFeedback feedback;
    feedback.connected = true;
    feedback.feedbackValid = true;
    feedback.ready = true;
    feedback.enabled = (m_targetVelocity != 0);
    feedback.running = (m_targetVelocity != 0);
    feedback.positionCounts = m_position;
    feedback.velocityCountsPerSecond = m_targetVelocity;
    feedback.errorCode = 0;
    feedback.modeLabel = QStringLiteral("速度模式 / 9");
    feedback.backendLabel = QStringLiteral("模拟数据 · 非真实电机");
    emit feedbackUpdated(feedback);
}

#ifndef CAN_SERVICE_BACKEND
RealJointController::RealJointController(QObject *parent)
    : IJointController(parent),
#ifdef Q_OS_LINUX
      m_worker(new RealJointWorker),
#else
      m_worker(nullptr),
#endif
      m_ready(false),
      m_connected(false),
      m_activeVelocityCountsPerSecond(0)
{
#ifdef Q_OS_LINUX
    qRegisterMetaType<JointFeedback>("JointFeedback");
    m_worker->moveToThread(&m_workerThread);
    connect(&m_workerThread, &QThread::finished,
            m_worker, &QObject::deleteLater);
    connect(m_worker, &RealJointWorker::feedbackUpdated,
            this, [this](const JointFeedback &feedback) {
                m_connected.store(feedback.connected);
                m_ready.store(feedback.ready && !feedback.motionFault);
                if (feedback.motionFault) {
                    m_ready.store(false);
                    if (m_commandLeaseTimer.isActive() ||
                        m_activeVelocityCountsPerSecond != 0) {
                        m_commandLeaseTimer.stop();
                        m_activeVelocityCountsPerSecond = 0;
                        emit commandRequested(0, false);
                    }
                }
                emit feedbackUpdated(feedback);
            }, Qt::QueuedConnection);
    connect(m_worker, &RealJointWorker::readinessChanged, this,
            [this](bool ready, const QString &reason) {
                m_ready.store(ready);
                emit readinessChanged(ready, reason);
            }, Qt::QueuedConnection);
    connect(this, &RealJointController::commandRequested,
            m_worker, &RealJointWorker::setCommand, Qt::QueuedConnection);
    connect(this, &RealJointController::activationRequested,
            m_worker, &RealJointWorker::activate, Qt::QueuedConnection);
    connect(this, &RealJointController::deactivationRequested,
            m_worker, &RealJointWorker::deactivate, Qt::QueuedConnection);
    connect(this, &RealJointController::faultResetRequested,
            m_worker, &RealJointWorker::requestFaultReset, Qt::QueuedConnection);
    m_commandLeaseTimer.setInterval(100);
    connect(&m_commandLeaseTimer, &QTimer::timeout, this, [this]() {
        emit commandRequested(m_activeVelocityCountsPerSecond, true);
    });
    m_workerThread.start();
#else
    JointFeedback feedback;
    feedback.modeLabel = QStringLiteral("实际模式");
    feedback.backendLabel = QStringLiteral("真实 EtherCAT 控制仅支持 Linux 目标");
    connect(this, &IJointController::feedbackUpdated, this,
            [this](const JointFeedback &value) {
                m_connected.store(value.connected);
            });
    emit feedbackUpdated(feedback);
#endif
}

RealJointController::~RealJointController()
{
    m_ready.store(false);
#ifdef Q_OS_LINUX
    m_commandLeaseTimer.stop();
    if (m_workerThread.isRunning()) {
        QMetaObject::invokeMethod(m_worker, "shutdown", Qt::BlockingQueuedConnection);
        m_workerThread.quit();
        m_workerThread.wait();
    }
#endif
}

void RealJointController::start(qint32 velocityCountsPerSecond)
{
#ifdef Q_OS_LINUX
    m_activeVelocityCountsPerSecond =
        qBound(-20000, velocityCountsPerSecond, 20000);
    emit commandRequested(m_activeVelocityCountsPerSecond, true);
    if (!m_commandLeaseTimer.isActive())
        m_commandLeaseTimer.start();
#else
    Q_UNUSED(velocityCountsPerSecond);
#endif
}

void RealJointController::stop()
{
#ifdef Q_OS_LINUX
    m_commandLeaseTimer.stop();
    m_activeVelocityCountsPerSecond = 0;
    emit commandRequested(0, false);
#endif
}

void RealJointController::emergencyStop()
{
    /* UI software stop request only; it is not a hardware safety circuit. */
    stop();
}

void RealJointController::activate()
{
#ifdef Q_OS_LINUX
    emit activationRequested();
#endif
}

void RealJointController::deactivate()
{
    m_ready.store(false);
    m_connected.store(false);
#ifdef Q_OS_LINUX
    m_commandLeaseTimer.stop();
    m_activeVelocityCountsPerSecond = 0;
    emit commandRequested(0, false);
    emit deactivationRequested();
#endif
}

void RealJointController::resetFault()
{
#ifdef Q_OS_LINUX
    emit faultResetRequested();
#endif
}
#endif
