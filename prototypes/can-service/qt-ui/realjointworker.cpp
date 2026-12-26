#include "realjointworker.h"

#include "joint_master.h"

#include <QByteArray>
#include <QtGlobal>

namespace {

QString resultReason(JointMasterResult result)
{
    switch (result) {
    case JOINT_MASTER_INVALID_ARGUMENT:
        return QStringLiteral("主站参数无效");
    case JOINT_MASTER_ALREADY_OPEN:
        return QStringLiteral("主站已打开");
    case JOINT_MASTER_NO_SLAVE:
        return QStringLiteral("未发现 EtherCAT 从站");
    case JOINT_MASTER_UNEXPECTED_SLAVE:
        return QStringLiteral("从站数量或身份与项目基线不符");
    case JOINT_MASTER_MAPPING_ERROR:
        return QStringLiteral("PDO 映射长度与项目基线不符");
    case JOINT_MASTER_STATE_ERROR:
        return QStringLiteral("从站未进入要求的 EtherCAT 状态");
    case JOINT_MASTER_NOT_OPEN:
        return QStringLiteral("主站尚未打开");
    case JOINT_MASTER_SOEM_ERROR:
        return QStringLiteral("SOEM 初始化或过程数据通信失败");
    case JOINT_MASTER_OK:
        return QString();
    }
    return QStringLiteral("未知主站错误");
}

QString reasonText(JointMasterReason reason)
{
    switch (reason) {
    case JOINT_MASTER_REASON_NONE:
        return QStringLiteral("控制器已就绪");
    case JOINT_MASTER_REASON_NOT_OPEN:
        return QStringLiteral("主站未连接");
    case JOINT_MASTER_REASON_INTERFACE:
        return QStringLiteral("未配置 EtherCAT 网卡");
    case JOINT_MASTER_REASON_SLAVE_COUNT:
        return QStringLiteral("从站数量不匹配");
    case JOINT_MASTER_REASON_IDENTITY:
        return QStringLiteral("从站身份不匹配");
    case JOINT_MASTER_REASON_PDO_MAP:
        return QStringLiteral("PDO 映射不匹配");
    case JOINT_MASTER_REASON_SAFE_OP:
        return QStringLiteral("从站未进入 SAFE_OP");
    case JOINT_MASTER_REASON_OPERATIONAL:
        return QStringLiteral("从站未进入 OP");
    case JOINT_MASTER_REASON_COMMUNICATION:
        return QStringLiteral("过程数据通信中断");
    case JOINT_MASTER_REASON_WKC:
        return QStringLiteral("工作计数器 WKC 不匹配");
    case JOINT_MASTER_REASON_FEEDBACK:
        return QStringLiteral("从站反馈无效或超时");
    case JOINT_MASTER_REASON_SHUTDOWN:
        return QStringLiteral("主站已关闭");
    }
    return QStringLiteral("控制器未就绪");
}

QString stateErrorText(JointSmError error)
{
    switch (error) {
    case JOINT_ERR_NONE:
        return QString();
    case JOINT_ERR_BAD_ARGUMENT:
        return QStringLiteral("控制状态机参数错误");
    case JOINT_ERR_COMMUNICATION:
        return QStringLiteral("EtherCAT 通信故障，运动已禁止");
    case JOINT_ERR_WKC:
        return QStringLiteral("WKC 异常，运动已禁止");
    case JOINT_ERR_FEEDBACK_INVALID:
        return QStringLiteral("反馈数据无效，运动已禁止");
    case JOINT_ERR_FEEDBACK_TIMEOUT:
        return QStringLiteral("反馈超时，运动已禁止");
    case JOINT_ERR_MODE_MISMATCH:
        return QStringLiteral("速度模式反馈异常，运动已禁止");
    case JOINT_ERR_SLAVE_ERROR:
        return QStringLiteral("从站报告驱动错误，运动已禁止");
    case JOINT_ERR_STATUS_MISMATCH:
        return QStringLiteral("驱动状态转换异常，运动已禁止");
    case JOINT_ERR_PHASE_TIMEOUT:
        return QStringLiteral("驱动状态转换超时，运动已禁止");
    case JOINT_ERR_COMMAND_TIMEOUT:
        return QStringLiteral("上层运动命令超时，运动已禁止");
    case JOINT_ERR_VELOCITY_RANGE:
        return QStringLiteral("目标速度超出软件限值，运动已禁止");
    }
    return QStringLiteral("控制状态机故障，运动已禁止");
}

} // namespace

RealJointWorker::RealJointWorker(QObject *parent)
    : QObject(parent),
      m_master(nullptr),
      m_timer(nullptr),
      m_lastCommandMs(0),
      m_velocityCountsPerSecond(0),
      m_requestRun(false),
      m_faultResetPending(false),
      m_active(false),
      m_lastReady(false),
      m_lastReason(QStringLiteral("实际控制器尚未激活"))
{
}

void RealJointWorker::activate()
{
    if (m_active)
        return;

    const QByteArray interfaceName = qgetenv("JOINT_ETHERCAT_IFACE");
    if (interfaceName.isEmpty()) {
        publishUnavailable(QStringLiteral(
            "请在启动程序前设置 JOINT_ETHERCAT_IFACE，明确指定 EtherCAT 网卡"));
        return;
    }

    m_clock.start();
    m_lastCommandMs = m_clock.elapsed();
    m_requestRun = false;
    m_faultResetPending = false;
    m_velocityCountsPerSecond = 0;
    m_master = joint_master_create();
    if (!m_master) {
        publishUnavailable(QStringLiteral("无法分配主站控制对象"));
        return;
    }

    JointMasterSnapshot snapshot = {};
    const JointMasterResult result = joint_master_open(
        m_master, interfaceName.constData(), static_cast<uint64_t>(m_clock.elapsed()),
        &snapshot);
    if (result != JOINT_MASTER_OK) {
        joint_master_destroy(m_master, static_cast<uint64_t>(m_clock.elapsed()));
        m_master = nullptr;
        const QString detail = resultReason(result);
        publishUnavailable(detail);
        return;
    }

    m_active = true;
    m_timer = new QTimer(this);
    m_timer->setTimerType(Qt::PreciseTimer);
    m_timer->setInterval(10);
    connect(m_timer, &QTimer::timeout, this, &RealJointWorker::processCycle);
    m_timer->start();
    publishSnapshot(snapshot);
}

void RealJointWorker::deactivate()
{
    if (m_timer) {
        m_timer->stop();
        delete m_timer;
        m_timer = nullptr;
    }
    m_requestRun = false;
    m_velocityCountsPerSecond = 0;
    if (m_master) {
        joint_master_destroy(m_master, static_cast<uint64_t>(m_clock.elapsed()));
        m_master = nullptr;
    }
    m_active = false;
    publishUnavailable(QStringLiteral("实际控制器已关闭"));
}

void RealJointWorker::setCommand(qint32 velocityCountsPerSecond, bool run)
{
    if (!m_active)
        return;
    m_velocityCountsPerSecond = run ? velocityCountsPerSecond : 0;
    m_requestRun = run;
    m_lastCommandMs = m_clock.elapsed();
}

void RealJointWorker::requestFaultReset()
{
    if (m_active)
        m_faultResetPending = true;
}

void RealJointWorker::shutdown()
{
    deactivate();
}

void RealJointWorker::processCycle()
{
    if (!m_active || !m_master)
        return;

    JointMasterSnapshot snapshot = {};
    const qint64 now = m_clock.elapsed();
    const qint64 age = qMax<qint64>(0, now - m_lastCommandMs);
    const uint8_t requestFaultReset = m_faultResetPending ? 1u : 0u;
    m_faultResetPending = false;
    joint_master_cycle(m_master, m_requestRun ? 1u : 0u,
                       m_velocityCountsPerSecond,
                       static_cast<uint32_t>(qMin<qint64>(age, UINT32_MAX)),
                       requestFaultReset, static_cast<uint64_t>(now), &snapshot);
    publishSnapshot(snapshot);
}

void RealJointWorker::publishSnapshot(const JointMasterSnapshot &snapshot)
{
    JointFeedback feedback;
    feedback.connected = snapshot.connected != 0u;
    feedback.feedbackValid = snapshot.feedback_valid != 0u;
    feedback.ready = snapshot.ready != 0u;
    feedback.enabled = snapshot.enabled != 0u;
    feedback.running = snapshot.running != 0u;
    feedback.motionFault = snapshot.sm_error != JOINT_ERR_NONE;
    feedback.positionCounts = snapshot.feedback.actual_position_counts;
    feedback.velocityCountsPerSecond = snapshot.feedback.actual_velocity_counts_s;
    feedback.statusword = snapshot.feedback.statusword;
    feedback.errorCode = snapshot.feedback.error_code;
    feedback.modeLabel = QStringLiteral("速度模式 / %1")
                             .arg(snapshot.feedback.mode_display);
    feedback.backendLabel = QStringLiteral("SOEM 实时过程数据");
    emit feedbackUpdated(feedback);

    const bool ready = snapshot.ready != 0u;
    QString reason = stateErrorText(snapshot.sm_error);
    if (reason.isEmpty())
        reason = reasonText(snapshot.reason);
    if (!ready && reason == QStringLiteral("控制器已就绪")) {
        reason = snapshot.feedback_valid
                     ? QStringLiteral("控制器尚未处于可接收运动命令的状态")
                     : QStringLiteral("等待有效的从站过程数据反馈");
    }
    if (ready != m_lastReady || reason != m_lastReason) {
        m_lastReady = ready;
        m_lastReason = reason;
        emit readinessChanged(ready, ready ? QString() : reason);
    }
}

void RealJointWorker::publishUnavailable(const QString &reason)
{
    m_lastReady = false;
    m_lastReason = reason;
    JointFeedback feedback;
    feedback.connected = false;
    feedback.feedbackValid = false;
    feedback.ready = false;
    feedback.modeLabel = QStringLiteral("速度模式 / 未连接");
    feedback.backendLabel = reason;
    emit feedbackUpdated(feedback);
    emit readinessChanged(false, reason);
}
