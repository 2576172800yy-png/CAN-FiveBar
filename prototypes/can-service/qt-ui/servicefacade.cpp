#include "jointcontroller.h"
#include "servicejointcontroller.h"

RealJointController::RealJointController(QObject *parent)
    : IJointController(parent), m_worker(nullptr), m_ready(false), m_connected(false),
      m_activeVelocityCountsPerSecond(0)
{
    if (qgetenv("JOINT_BACKEND") != QByteArray("can_service")) return;
    ServiceJointController *service = new ServiceJointController(this);
    connect(service, &IJointController::feedbackUpdated, this, [this](const JointFeedback &value) {
        m_connected.store(value.connected); m_ready.store(value.ready); emit feedbackUpdated(value);
    });
    connect(service, &IJointController::readinessChanged, this, [this](bool ready, const QString &reason) {
        m_ready.store(ready); emit readinessChanged(ready, reason);
    });
}
RealJointController::~RealJointController() {}
void RealJointController::activate() { auto s = findChild<ServiceJointController *>(); if (s) s->activate(); else emit readinessChanged(false, QStringLiteral("未选择 CAN 服务后端")); }
void RealJointController::deactivate() { auto s = findChild<ServiceJointController *>(); if (s) s->deactivate(); m_ready.store(false); m_connected.store(false); }
void RealJointController::start(qint32 speed) { auto s = findChild<ServiceJointController *>(); if (s) s->start(speed); }
void RealJointController::stop() { auto s = findChild<ServiceJointController *>(); if (s) s->stop(); }
void RealJointController::emergencyStop() { auto s = findChild<ServiceJointController *>(); if (s) s->emergencyStop(); }
void RealJointController::resetFault() { auto s = findChild<ServiceJointController *>(); if (s) s->resetFault(); }
