#include "servicejointcontroller.h"
#include <QDateTime>
#include <QDebug>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QStringList>
#include <QUrl>
#include <QtMath>

ServiceJointController::ServiceJointController(QObject *parent) : IJointController(parent)
{
    qRegisterMetaType<JointFeedback>("JointFeedback");
    m_poll.setInterval(100);
    /* 停止/急停的应答看门狗。它只服务于界面判断“服务是否已确认”，不改动心跳
     * 周期（m_poll 仍是 100 ms）与命令租期（服务端 hold/lease 参数未动）。
     * 服务端等待驱动接受停止帧最多约 0.5 s，这里留 2 s 余量。 */
    m_stopAckTimer.setSingleShot(true);
    m_stopAckTimer.setInterval(2000);
    connect(&m_stopAckTimer, &QTimer::timeout, this, &ServiceJointController::onStopAckExpired);
    /* 停止失败后的锁定窗：2.5 s 内即使 status 新鲜也不认“回读就绪”，
     * 超时后解除锁定，由随后的 status 按既有判据恢复。 */
    m_stopFailureTimer.setSingleShot(true);
    m_stopFailureTimer.setInterval(2500);
    connect(&m_stopFailureTimer, &QTimer::timeout, this, &ServiceJointController::onStopFailureExpired);
    /* b36-c06：sleep/wake 的应答看门狗。休眠在 #2 上要等 0x201 静默判定，
     * #1 上要等满 1.5 s 窗口才发现没有睡眠语义，8 s 是两者之上留的余量。 */
    m_sleepAckTimer.setSingleShot(true);
    m_sleepAckTimer.setInterval(8000);
    connect(&m_sleepAckTimer, &QTimer::timeout, this, &ServiceJointController::onSleepAckExpired);
    /* 断线自动重连：1 s 一次。服务端单客户端，服务重启或被别的客户端接管后旧连
     * 接必然断，界面必须自己接回去，否则永久「未连上服务」。只在 activate 之后
     * 工作；deactivate/析构停表。 */
    m_reconnect.setInterval(1000);
    connect(&m_reconnect, &QTimer::timeout, this, &ServiceJointController::onReconnectTick);
    connect(&m_poll, &QTimer::timeout, this, [this]() {
        /* b36-c06：sleep/wake 在途期间服务端是阻塞的（休眠要等静默判定），
         * 这条连接上的 status 会排队。暂停轮询，回包按序到达后再继续。 */
        if (m_pendingSleep != -1 || m_pendingWake != -1) return;
        if (m_ready && (!m_lastFeedback.isValid() || m_lastFeedback.elapsed() > 300))
            setUnavailable(QStringLiteral("回读已过期"));
        request(QStringLiteral("status"));
        /* 休眠态没有专用推送，靠 1 s 一次的 sleep_state 跟上（徽标要显示
         * 别处发起的休眠，比如另一个客户端或服务恢复）。 */
        if (++m_pollTicks % 10 == 0) request(QStringLiteral("sleep_state"));
    });
    connect(&m_socket, &QTcpSocket::connected, this, [this]() {
        if (m_reconnectAttempts > 0) {
            qInfo().noquote() << "UI_RECONNECT ok attempts=" << m_reconnectAttempts;
            m_reconnectAttempts = 0;
        }
        m_reconnect.stop();
        setUnavailable(QStringLiteral("回读未就绪"));
        request(QStringLiteral("status"));
        /* 重连后必须重查休眠态：断线期间服务可能已被别的客户端休眠，
         * 沿用旧徽标会让操作员照着错的置灰状态去点按。 */
        requestSleepState();
        /* b39-c03：断线期间的松手在这里补发，别让它们等下一次操作。 */
        flushPendingReleases();
        m_poll.start();
    });
    connect(&m_socket, &QTcpSocket::readyRead, this, &ServiceJointController::readResponses);
    connect(&m_socket, &QTcpSocket::disconnected, this, [this]() {
        m_poll.stop(); m_buffer.clear();
        /* 断线后停止请求已不可能再收到应答，陈旧 pending 留到重连只会误报。 */
        m_stopAckTimer.stop(); m_pendingStops.clear();
        m_pendingMotions.clear(); m_pathActive = false;
        /* 休眠请求同样不会再有应答：当成未确认，状态镜像回 UNKNOWN。 */
        m_sleepAckTimer.stop();
        if (m_pendingSleep != -1 || m_pendingWake != -1) {
            m_pendingSleep = m_pendingWake = -1;
            emit sleepResult(false, QStringLiteral("UNKNOWN"),
                             QStringLiteral("服务断开，休眠/唤醒未确认；重连后会重新查询状态"));
        }
        setSleepState(QStringLiteral("UNKNOWN"), QString(), -1);
        /* 设基准同样不会再有应答：明确告诉操作员「未确认」，不能当成已保存。 */
        if (m_pendingBase != -1) {
            m_pendingBase = -1;
            emit baseSetResult(false, QStringLiteral("服务断开，基准未确认是否已保存"));
        }
        emit poseUpdated(QJsonObject());
        emit positionPathUpdated(false, QString());
        setUnavailable(QStringLiteral("未连上服务"));
        /* 仍在「实际模式」就自己接回去；1 s 一次，连上后 connected 处理会停表。 */
        if (m_active && !m_reconnect.isActive()) m_reconnect.start();
    });
}

/* 成员按声明逆序析构，m_socket 是最后销毁的一个；若它仍连着本对象的槽，
 * 析构时的 disconnected 回调会碰到已经销毁的定时器与容器（VM 上表现为
 * free(): invalid pointer 的堆破坏）。析构体里先断开信号和连接再让成员销毁。 */
ServiceJointController::~ServiceJointController()
{
    /* 重连表先停：每秒一次的计时器若在析构过程中触发，会去碰正在销毁的 socket。 */
    m_active = false;
    m_reconnect.stop();
    disconnect(&m_socket, nullptr, this, nullptr);
    m_socket.abort();
}

/* 切到「实际模式」：记下“允许连接”，立刻试一次并起 1 s 重试表。
 * 首连失败不再需要人工干预——表会一直试到连上为止。 */
void ServiceJointController::activate()
{
    m_active = true;
    m_reconnectAttempts = 0;
    connectToService(true);
    if (m_active && !m_reconnect.isActive()) m_reconnect.start();
}

/* announce=true 只在切模式/首次连接时用，避免每秒重试都把横幅重写一遍。 */
void ServiceJointController::connectToService(bool announce)
{
    if (!m_active) return;
    if (m_socket.state() != QAbstractSocket::UnconnectedState) return;  // 连上或正在连，等结果
    QString value = qEnvironmentVariable("JOINT_SERVICE_URL", "tcp://127.0.0.1:47800");
    if (!value.contains(QStringLiteral("://"))) value.prepend(QStringLiteral("tcp://"));
    QUrl url(value);
    if (url.host().isEmpty() || url.port() <= 0 || url.port() > 65535) {
        /* 地址写错重试也没用：停表，别每秒刷一行日志。 */
        m_active = false;
        m_reconnect.stop();
        setUnavailable(QStringLiteral("服务地址无效"));
        return;
    }
    if (announce) setUnavailable(QStringLiteral("未连上服务"));
    m_socket.connectToHost(url.host(), static_cast<quint16>(url.port()));
}

void ServiceJointController::onReconnectTick()
{
    if (!m_active) { m_reconnect.stop(); return; }
    if (m_socket.state() == QAbstractSocket::ConnectedState) { m_reconnect.stop(); return; }
    if (m_socket.state() == QAbstractSocket::ConnectingState) return;  // 上一次还没出结果
    ++m_reconnectAttempts;
    qWarning().noquote() << "UI_RECONNECT attempt" << m_reconnectAttempts;
    connectToService(false);
}

void ServiceJointController::deactivate()
{
    m_active = false;
    m_reconnect.stop();
    m_reconnectAttempts = 0;
    m_poll.stop(); m_socket.abort(); m_buffer.clear();
    /* 停止请求随连接一起作废，别让看门狗在别的状态下误弹“未确认”。 */
    m_stopAckTimer.stop(); m_pendingStops.clear();
    m_pendingMotions.clear(); m_pathActive = false;
    m_pendingBase = -1;
    m_sleepAckTimer.stop(); m_pendingSleep = m_pendingWake = -1;
    setSleepState(QStringLiteral("UNKNOWN"), QString(), -1);
    emit poseUpdated(QJsonObject());
    emit positionPathUpdated(false, QString());
    setUnavailable(QStringLiteral("未连上服务"));
}

bool ServiceJointController::isConnected() const { return m_socket.state() == QAbstractSocket::ConnectedState; }
bool ServiceJointController::isReady() const { return isConnected() && m_ready; }
void ServiceJointController::start(qint32 speed)
{
    if (!isReady() || speed == 0) return;
    jogAxis(QStringLiteral("A"), speed > 0 ? 1 : -1);
}
void ServiceJointController::jogAxis(const QString &axis, int direction)
{
    if (!isReady() || (axis != QStringLiteral("A") && axis != QStringLiteral("B")) || (direction != 1 && direction != -1)) {
        emit jogRejected(QStringLiteral("控制器未就绪或点动参数无效")); return;
    }
    QJsonObject payload{{QStringLiteral("axis"), axis}, {QStringLiteral("direction"), direction}};
    QJsonObject msg{{QStringLiteral("id"), ++m_id}, {QStringLiteral("type"), QStringLiteral("jog")},
                    {QStringLiteral("payload"), payload}};
    m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n');
}
qint64 ServiceJointController::jogHold(const QString &axis, int direction, int level)
{
    if (!isReady()) { emit jogRejected(QStringLiteral("控制器未就绪")); return -1; }
    QJsonObject payload{{QStringLiteral("axis"), axis}, {QStringLiteral("direction"), direction},
                        {QStringLiteral("level"), level}};
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), QStringLiteral("jog_hold")},
                    {QStringLiteral("payload"), payload}};
    const qint64 written = m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n');
    if (written < 0) return -1;
    /* b39-c02：双端时间戳打点。只加日志，不改请求内容与顺序。
     * TS 行格式固定 `TS <epoch_ms> <tag> k=v...`，与板端 strace -tt 的墙钟同源可直接对表。 */
    qInfo().noquote() << QStringLiteral("TS %1 hold_sent id=%2 axis=%3 dir=%4 level=%5 bytes=%6")
                             .arg(QDateTime::currentMSecsSinceEpoch()).arg(id).arg(axis)
                             .arg(direction).arg(level).arg(written);
    return id;
}
void ServiceJointController::jogRelease(const QString &axis)
{
    if (!isConnected()) {
        /* b39-c03（缺陷 B）：断线这一下松手以前被静默丢掉（直接 return），只剩
         * 服务端 1000 ms 租期兜底。现在先记进待发集合，连上后立刻补发。 */
        m_pendingReleases.insert(axis);
        qInfo().noquote() << QStringLiteral("TS %1 release_queued axis=%2 connected=0 pending=%3")
                                 .arg(QDateTime::currentMSecsSinceEpoch()).arg(axis)
                                 .arg(m_pendingReleases.size());
        return;
    }
    sendRelease(axis, QStringLiteral("release_sent"));
}

/* 发一条 jog_release。写失败重试一次（同一行原样重发，服务端对重复 release 幂等）；
 * 仍失败就排队等重连，绝不静默丢弃。正常路径的命令字节与 id 序列与加固前一致。 */
void ServiceJointController::sendRelease(const QString &axis, const QString &tag)
{
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), QStringLiteral("jog_release")},
                    {QStringLiteral("payload"), QJsonObject{{QStringLiteral("axis"), axis}}}};
    const QByteArray line = QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n';
    /* JOINT_TEST_WRITE_FAIL 只是离屏用例制造 write()<0 的钩子（板端从不设置）。 */
    qint64 written = qEnvironmentVariableIsSet("JOINT_TEST_WRITE_FAIL") ? -1 : m_socket.write(line);
    if (written < 0) {
        written = m_socket.write(line);
        qInfo().noquote() << QStringLiteral("TS %1 %2 id=%3 axis=%4 bytes=%5")
                                 .arg(QDateTime::currentMSecsSinceEpoch())
                                 .arg(written < 0 ? QStringLiteral("release_retry_failed")
                                                  : QStringLiteral("release_retry_ok"))
                                 .arg(id).arg(axis).arg(written);
    }
    if (written < 0) {
        m_pendingReleases.insert(axis);
        qInfo().noquote() << QStringLiteral("TS %1 release_queued_write_failed id=%2 axis=%3 pending=%4")
                                 .arg(QDateTime::currentMSecsSinceEpoch()).arg(id).arg(axis)
                                 .arg(m_pendingReleases.size());
        return;
    }
    m_pendingRelease = id;
    qInfo().noquote() << QStringLiteral("TS %1 %2 id=%3 axis=%4 bytes=%5")
                             .arg(QDateTime::currentMSecsSinceEpoch()).arg(tag).arg(id).arg(axis).arg(written);
}

/* 重连后把断线期间攒下的松手按轴补发一次。顺序由发送时的 m_id 决定，与断线前
 * 的先后无关——服务端只关心「该轴现在不该再按着」，重复 release 无副作用。 */
void ServiceJointController::flushPendingReleases()
{
    if (m_pendingReleases.isEmpty()) return;
    QStringList axes;
    for (const QString &axis : m_pendingReleases) axes.append(axis);
    m_pendingReleases.clear();
    for (const QString &axis : axes) {
        qInfo().noquote() << QStringLiteral("TS %1 release_resend axis=%2 pending=%3")
                                 .arg(QDateTime::currentMSecsSinceEpoch()).arg(axis).arg(axes.size());
        sendRelease(axis, QStringLiteral("release_sent"));
    }
}
qint64 ServiceJointController::requestShapePath(const QString &shape, const QList<double> &sizeCm,
                                               const QString &direction)
{
    if (shape != QStringLiteral("line") && shape != QStringLiteral("rect")) {
        emit motionRejected(QStringLiteral("图形类型无效"));
        return -1;
    }
    if (sizeCm.size() != 2) {
        emit motionRejected(QStringLiteral("图形尺寸需要两个数字"));
        return -1;
    }
    QJsonObject payload{{QStringLiteral("shape"), shape},
                        {QStringLiteral("size_cm"), QJsonArray{sizeCm.at(0), sizeCm.at(1)}},
                        {QStringLiteral("direction"), direction}};
    return sendMotion(QStringLiteral("shape_path"), payload);
}

qint64 ServiceJointController::requestMoveHome()
{
    return sendMotion(QStringLiteral("home"), QJsonObject());
}

qint64 ServiceJointController::requestMoveAngle(double angleA, double angleB)
{
    if (!qIsFinite(angleA) || !qIsFinite(angleB)) {
        emit motionRejected(QStringLiteral("角度必须是有限数字"));
        return -1;
    }
    QJsonObject payload{{QStringLiteral("angle_a"), angleA}, {QStringLiteral("angle_b"), angleB}};
    return sendMotion(QStringLiteral("move_angle"), payload);
}

/* b31-c01：设基准。它与位置动作无关（不动电机），但要求回读就绪——服务端也要
 * 用当前 counts 与当前姿态角写文件，回读过期时设出来的基准没有意义。不走
 * sendMotion：那里会因 position_path.active 拒绝，而设基准恰好不需要动路径。 */
qint64 ServiceJointController::requestSetBase()
{
    return sendSetBase(QJsonObject());
}

/* b33-c04：用已知角度重建基准。payload 只多出服务端 b32-c05 起支持的可选字段
 * angle_a/angle_b（-360..360 有限实数，两轴必须一起给），请求类型仍是 set_base，
 * 不新增类型、不改字段名。角度非法时本地直接拒绝，不把坏值发给服务端。 */
qint64 ServiceJointController::requestSetBase(double angleA, double angleB)
{
    if (!qIsFinite(angleA) || !qIsFinite(angleB)
        || qAbs(angleA) > 360.0 || qAbs(angleB) > 360.0) {
        emit baseSetResult(false, QStringLiteral("已知角度无效（须为 -360..360 内的两个有限数），基准未保存"));
        return -1;
    }
    QJsonObject payload{{QStringLiteral("angle_a"), angleA}, {QStringLiteral("angle_b"), angleB}};
    return sendSetBase(payload);
}

/* b36-c06：休眠/唤醒入口。请求形状来自服务端 b36-c05，逐字对齐：
 *   sleep       {} → {ok:true, payload:{state:"slept", silence_ms:N}}
 *                    或 {ok:false, error:{code, message}}
 *   wake        {} → {ok:true, payload:{state:"online", first_201_ms:N}}
 *   sleep_state {} → {ok:true, payload:{state, since, since_epoch, silence_ms, last_error}}
 * 界面不把“我发过了”当成功：终态只认回包，超时按未确认报；发请求时先把徽标
 * 切到过渡态（休眠中…/唤醒中…），保证操作员在 1 s 内看到反应。 */
void ServiceJointController::requestSleep()
{
    if (!isConnected()) {
        emit sleepResult(false, QStringLiteral("UNKNOWN"), QStringLiteral("未连上服务，无法休眠"));
        return;
    }
    if (m_pendingSleep != -1 || m_pendingWake != -1) {
        emit sleepResult(false, m_sleepState, QStringLiteral("上一次休眠/唤醒还在等应答，请稍候"));
        return;
    }
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), QStringLiteral("sleep")},
                    {QStringLiteral("payload"), QJsonObject{}}};
    if (m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n') < 0) {
        emit sleepResult(false, m_sleepState, QStringLiteral("休眠请求写入服务连接失败"));
        return;
    }
    m_pendingSleep = id;
    m_sleepAckTimer.start();
    setSleepState(QStringLiteral("SLEEPING"), QString(), -1);
    qInfo().noquote() << "UI_SLEEP request id=" << id;
}

void ServiceJointController::requestWake()
{
    if (!isConnected()) {
        emit sleepResult(false, QStringLiteral("UNKNOWN"), QStringLiteral("未连上服务，无法唤醒"));
        return;
    }
    if (m_pendingSleep != -1 || m_pendingWake != -1) {
        emit sleepResult(false, m_sleepState, QStringLiteral("上一次休眠/唤醒还在等应答，请稍候"));
        return;
    }
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), QStringLiteral("wake")},
                    {QStringLiteral("payload"), QJsonObject{}}};
    if (m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n') < 0) {
        emit sleepResult(false, m_sleepState, QStringLiteral("唤醒请求写入服务连接失败"));
        return;
    }
    m_pendingWake = id;
    m_sleepAckTimer.start();
    setSleepState(QStringLiteral("WAKING"), QString(), -1);
    qInfo().noquote() << "UI_WAKE request id=" << id;
}

void ServiceJointController::requestSleepState()
{
    if (!isConnected()) return;
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), QStringLiteral("sleep_state")},
                    {QStringLiteral("payload"), QJsonObject{}}};
    m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n');
}

bool ServiceJointController::sleepBlocksMotion() const
{
    /* FAULT 也拦：服务端在该态下同样回 E_BUSY，界面不该让操作员先点一次
     * 再吃一个错误——置灰 + 横幅提示更诚实。 */
    return m_sleepState == QStringLiteral("SLEEPING")
        || m_sleepState == QStringLiteral("ASLEEP")
        || m_sleepState == QStringLiteral("WAKING")
        || m_sleepState == QStringLiteral("FAULT");
}

void ServiceJointController::setSleepState(const QString &state, const QString &since, int silenceMs)
{
    static const QStringList known = {QStringLiteral("ONLINE"), QStringLiteral("SLEEPING"),
                                      QStringLiteral("ASLEEP"), QStringLiteral("WAKING"),
                                      QStringLiteral("FAULT"), QStringLiteral("UNKNOWN")};
    QString next = state.trimmed().toUpper();
    if (!known.contains(next)) next = QStringLiteral("UNKNOWN");
    if (next == m_sleepState) return;
    m_sleepState = next;
    qInfo().noquote() << "UI_SLEEP_STATE state=" << m_sleepState
                      << "since=" << since << "silence_ms=" << silenceMs;
    emit sleepStateUpdated(m_sleepState, since, silenceMs);
}

void ServiceJointController::onSleepAckExpired()
{
    if (m_pendingSleep == -1 && m_pendingWake == -1) return;
    const QString what = m_pendingSleep != -1 ? QStringLiteral("休眠") : QStringLiteral("唤醒");
    m_pendingSleep = m_pendingWake = -1;
    qWarning().noquote() << "UI_SLEEP_UNCONFIRMED kind=" << what;
    emit sleepResult(false, m_sleepState,
                     what + QStringLiteral("请求未确认：8 秒内未收到服务应答，请到板端检查服务与心跳"));
}

QString ServiceJointController::sleepErrorText(const QString &code, const QJsonObject &detail) const
{
    const QString message = detail.value(QStringLiteral("message")).toString().trimmed();
    const QHash<QString, QString> descriptions = {
        {QStringLiteral("E_BUSY"), QStringLiteral("有运动任务在跑，等它结束再休眠（任务未被打断）")},
        {QStringLiteral("E_NO_SLEEP_SEMANTICS"),
         QStringLiteral("从站没有睡眠语义（#1 回传版只保回传），已自动回到在线")},
        {QStringLiteral("E_NOT_READY"), QStringLiteral("控制服务未就绪")},
        {QStringLiteral("E_AXIS_FAULT"), QStringLiteral("轴故障，无法休眠")},
        {QStringLiteral("E_STALE_FEEDBACK"), QStringLiteral("回传已过期，无法判断是否睡着")}};
    const QString description = descriptions.value(code);
    QString text = description.isEmpty() ? QStringLiteral("休眠/唤醒失败") : description;
    if (!code.isEmpty()) text = code + QStringLiteral("：") + text;
    if (!message.isEmpty() && !text.contains(message))
        text += QStringLiteral("（服务应答：") + message + QStringLiteral("）");
    return text;
}

qint64 ServiceJointController::sendSetBase(const QJsonObject &payload)
{
    if (!isReady()) {
        emit baseSetResult(false, QStringLiteral("控制器未就绪，请等回读恢复再设基准"));
        return -1;
    }
    if (m_pendingBase != -1) {
        emit baseSetResult(false, QStringLiteral("上一次设基准还在等应答，请稍候"));
        return -1;
    }
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), QStringLiteral("set_base")},
                    {QStringLiteral("payload"), payload}};
    if (m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n') < 0) {
        emit baseSetResult(false, QStringLiteral("请求写入服务连接失败，基准未保存"));
        return -1;
    }
    m_pendingBase = id;
    return id;
}

/* 三个位置入口的共用闸门：与按住点动一致（实际模式 + 回读就绪），并且
 * position_path.active 时不再起新动作；停止/急停不走这里，永远可发。 */
qint64 ServiceJointController::sendMotion(const QString &type, const QJsonObject &payload)
{
    if (!isReady()) {
        emit motionRejected(QStringLiteral("控制器未就绪，请等回读恢复"));
        return -1;
    }
    if (m_pathActive) {
        emit motionRejected(QStringLiteral("正在跑图形/到位（执行中），等它结束，或先按『急停／停止』"));
        return -1;
    }
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), type},
                    {QStringLiteral("payload"), payload}};
    if (m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n') < 0) {
        emit motionRejected(QStringLiteral("请求写入服务连接失败"));
        return -1;
    }
    m_pendingMotions.insert(id);
    return id;
}

QString ServiceJointController::motionErrorText(const QString &code, const QJsonObject &detail) const
{
    const QString message = detail.value(QStringLiteral("message")).toString().trimmed();
    const QHash<QString, QString> descriptions = {
        {QStringLiteral("E_UNREACHABLE"), QStringLiteral("当前姿态画不出该图形，请先点「恢复默认姿态」再试")},
        {QStringLiteral("E_STALE_FEEDBACK"), QStringLiteral("电机反馈已过期，请稍后重试")},
        {QStringLiteral("E_DELTA"), QStringLiteral("目标过远，请分次下发或先恢复默认姿态")},
        {QStringLiteral("E_NOT_READY"), QStringLiteral("控制服务未就绪：发送泵忙或已有动作")},
        {QStringLiteral("E_LIMIT"), QStringLiteral("目标超出允许范围")},
        {QStringLiteral("E_POSITION_START"), QStringLiteral("当前计数与请求起点不符，请重试")},
        {QStringLiteral("E_AXIS_FAULT"), QStringLiteral("轴故障或回传锁止，请检查")},
        {QStringLiteral("E_BASE_STALE"), QStringLiteral("编码器基准已失效，请先标定零点")},
        {QStringLiteral("E_INVALID_POSITION"), QStringLiteral("请求参数无效")}};
    const QString description = descriptions.value(code);
    QString text = description.isEmpty() ? QStringLiteral("位置请求被拒") : description;
    if (!code.isEmpty()) text = code + QStringLiteral("：") + text;
    if (!description.isEmpty() && !message.isEmpty() && !text.contains(message))
        text += QStringLiteral("（服务应答：") + message + QStringLiteral("）");
    if (description.isEmpty() && !message.isEmpty()) text += QStringLiteral("：") + message;
    return text;
}

/* b31-c01：set_base 的中文解释。服务端已经在 message 里写了具体中文原因（回传未
 * 就绪 / 基准文件写入失败：…），优先原样给操作员，别用泛化文案覆盖细节。 */
QString ServiceJointController::baseErrorText(const QString &code, const QJsonObject &detail) const
{
    const QString message = detail.value(QStringLiteral("message")).toString().trimmed();
    if (!message.isEmpty()) return message;
    if (code == QStringLiteral("E_STALE_FEEDBACK"))
        return QStringLiteral("电机反馈已过期，请稍后重试");
    if (code.isEmpty()) return QStringLiteral("设基准失败，服务未说明原因");
    return QStringLiteral("设基准失败（") + code + QStringLiteral("）");
}

/* 与停止应答同一套严格配对：只有仍在待确认表里的 id 才改变界面状态，
 * 迟到/重复应答整条忽略。id 缺失且只有一条待确认时兜底。 */
bool ServiceJointController::takePendingMotion(qint64 id)
{
    if (id != 0 && m_pendingMotions.contains(id)) {
        m_pendingMotions.remove(id);
        return true;
    }
    if (id == 0 && m_pendingMotions.size() == 1) {
        const qint64 only = *m_pendingMotions.constBegin();
        m_pendingMotions.remove(only);
        return true;
    }
    return false;
}

void ServiceJointController::stop() { requestStop(QStringLiteral("stop")); }
void ServiceJointController::emergencyStop() { requestStop(QStringLiteral("estop")); }
void ServiceJointController::resetFault()
{
    emit readinessChanged(false, QStringLiteral("服务不支持故障复位"));
}

void ServiceJointController::setUnavailable(const QString &reason)
{
    m_ready = false;
    m_pathActive = false;
    /* b33-c04：离线时不再展示上一次的状态提示，避免「已恢复」文案留着误导；
     * 保留已知标记（再次 online 时若取值相同仍需重新发出）。 */
    if (m_hintContinuityRestored || m_hintBaseStale) {
        m_hintContinuityRestored = false;
        m_hintBaseStale = false;
        emit baseStateHintsUpdated(false, false);
    }
    m_stateHintsKnown = false;
    /* b42-c01：断线后不能再保留「接近限位」的警告，否则恢复连接前一直误导。 */
    if (!m_hintLimit.isEmpty()) {
        m_hintLimit.clear();
        emit limitHintUpdated(QString());
    }
    emit axisStatus(QJsonObject());
    emit poseUpdated(QJsonObject());
    emit positionPathUpdated(false, QString());
    emit readinessChanged(false, reason);
}

/* 停止/急停专用：线上报文形状与改动前完全一致（id/type/payload，payload 为空
 * 对象，type 仍是 "stop"/"estop"），只是登记待确认的 id 并启动应答看门狗。 */
void ServiceJointController::requestStop(const QString &kind)
{
    if (!isConnected()) {
        failStop(kind, QStringLiteral("停止未能送到总线，请人工确认/断 12 V（未连上服务）"));
        return;
    }
    const qint64 id = ++m_id;
    QJsonObject msg{{QStringLiteral("id"), id}, {QStringLiteral("type"), kind},
                    {QStringLiteral("payload"), QJsonObject{}}};
    if (m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n') < 0) {
        failStop(kind, QStringLiteral("停止未能送到总线，请人工确认/断 12 V（服务连接写入失败）"));
        return;
    }
    m_pendingStops.insert(id, kind);
    m_stopAckTimer.start();
}

/* 停止失败/未确认时保持保守：就绪位必须为 false，reason 用诚实文案，并进入
 * 2.5 s 锁定窗——否则下一条 status（≤100 ms）马上又判“回读就绪”，横幅与按钮
 * 会和“停止未确认”的提示自相矛盾。这里刻意不清空 A/B 轴显示：操作员要靠最后
 * 一帧反馈判断现场；锁定窗结束后由后续 status 按既有判据恢复。 */
void ServiceJointController::failStop(const QString &kind, const QString &reason)
{
    qWarning().noquote() << "UI_STOP_REJECTED kind=" << kind << "reason=" << reason;
    m_stopFailed = true;
    m_stopFailureTimer.start();
    m_ready = false;
    emit stopRejected(kind, reason);
    emit readinessChanged(false, reason);
}

void ServiceJointController::onStopAckExpired()
{
    if (m_pendingStops.isEmpty()) return;
    QStringList kinds;
    for (auto it = m_pendingStops.constBegin(); it != m_pendingStops.constEnd(); ++it)
        if (!kinds.contains(it.value())) kinds.append(it.value());
    m_pendingStops.clear();
    /* 超时不代表停止没有送达，也不代表送达，只能报“未确认”，不得报成功。 */
    const QString reason = QStringLiteral("停止请求未确认：%1 秒内未收到服务应答，请人工确认/断 12 V")
                               .arg(m_stopAckTimer.interval() / 1000.0, 0, 'f', 1);
    qWarning().noquote() << "UI_STOP_UNCONFIRMED kind=" << kinds.join(QLatin1Char(',')) << "reason=" << reason;
    /* 超时同样是“停止未确认”，要进同一个锁定窗，否则下一条 status 会立刻
     * 把界面翻回“回读就绪”。 */
    m_stopFailed = true;
    m_stopFailureTimer.start();
    for (const QString &kind : kinds) emit stopRejected(kind, reason);
    m_ready = false;
    emit readinessChanged(false, reason);
}

void ServiceJointController::onStopFailureExpired()
{
    /* 锁定窗到点后只解除标记，不主动宣布就绪：下一次 status 若仍不新鲜或
     * heartbeat_active=false，就绪位继续保持 false。 */
    m_stopFailed = false;
}

/* 严格配对（b24-c01）：只有 id 命中 m_pendingStops 才算匹配。
 * - 应答没有可用 id（缺失/为 0）：仅当同类型 pending 恰好只有 1 条时才兜底，
 *   否则无从判断它答复的是哪一条。
 * - 有 id 但不匹配：绝不按类型兜底，也绝不清任何 pending。
 * 理由：迟到应答不得覆盖“停止未确认”，也不得清掉新请求——否则一条 3 秒前
 * 超时请求的 ok:true 会解除刚刚重新进入的锁定，或把 stop#2 的 pending 抹掉
 * 导致它既不被确认也不报未确认。 */
bool ServiceJointController::takePendingStop(qint64 id, const QString &kind)
{
    bool found = false;
    if (id != 0 && m_pendingStops.contains(id)) {
        m_pendingStops.remove(id);
        found = true;
    }
    if (!found && id == 0) {
        /* 唯一可接受的兜底：应答没带 id，而同类型只挂着一条请求。 */
        int sameKind = 0;
        qint64 onlyId = 0;
        for (auto it = m_pendingStops.constBegin(); it != m_pendingStops.constEnd(); ++it) {
            if (it.value() == kind) { ++sameKind; onlyId = it.key(); }
        }
        if (sameKind == 1) {
            m_pendingStops.remove(onlyId);
            found = true;
        }
    }
    if (m_pendingStops.isEmpty()) m_stopAckTimer.stop();
    return found;
}

QString ServiceJointController::stopErrorText(const QString &code, const QJsonObject &detail) const
{
    const QString message = detail.value(QStringLiteral("message")).toString().trimmed();
    if (code == QStringLiteral("E_NOT_READY")) {
        /* 服务端已收紧停止语义：只有驱动接受了至少一帧停止才回 ok:true。
         * 因此 E_NOT_READY 意味着停止没有送到总线，必须让操作员去人工确认；
         * 这条分支绝不能再落到泛化的“控制服务未就绪”。 */
        QString text = QStringLiteral("停止未能送到总线，请人工确认/断 12 V");
        if (!message.isEmpty() && !text.contains(message))
            text += QStringLiteral("（服务应答：") + message + QStringLiteral("）");
        return text;
    }
    const QHash<QString, QString> descriptions = {
        {QStringLiteral("E_LEVEL"), QStringLiteral("速度档超出允许范围")},
        {QStringLiteral("E_NO_HEARTBEAT"), QStringLiteral("发送心跳未就绪")},
        {QStringLiteral("E_STALE_FEEDBACK"), QStringLiteral("电机反馈已过期")},
        {QStringLiteral("E_AXIS_FAULT"), QStringLiteral("电机轴故障，请检查")},
        {QStringLiteral("E_LIMIT"), QStringLiteral("已到运动限位")}};
    const QString description = descriptions.value(code);
    QString text = code + QStringLiteral("：") +
                   (description.isEmpty()
                        ? (message.isEmpty() ? QStringLiteral("服务未说明原因") : message)
                        : description);
    /* 其他错误码保留既有中文映射，同时把服务端 message 附在后面，细节不吞。 */
    if (!description.isEmpty() && !message.isEmpty() && !text.contains(message))
        text += QStringLiteral("（服务应答：") + message + QStringLiteral("）");
    return text;
}

void ServiceJointController::request(const QString &kind)
{
    if (!isConnected()) { setUnavailable(QStringLiteral("未连上服务")); return; }
    QJsonObject msg{{QStringLiteral("id"), ++m_id}, {QStringLiteral("type"), kind},
                    {QStringLiteral("payload"), QJsonObject{}}};
    m_socket.write(QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n');
}

void ServiceJointController::readResponses()
{
    m_buffer += m_socket.readAll();
    if (m_buffer.size() > 8192) { m_socket.abort(); setUnavailable(QStringLiteral("服务数据过长")); return; }
    int index;
    while ((index = m_buffer.indexOf('\n')) >= 0) {
        QByteArray line = m_buffer.left(index); m_buffer.remove(0, index + 1);
        QJsonParseError error;
        QJsonDocument doc = QJsonDocument::fromJson(line, &error);
        if (error.error != QJsonParseError::NoError || !doc.isObject()) {
            m_socket.abort(); setUnavailable(QStringLiteral("服务响应无效")); return;
        }
        QJsonObject response = doc.object();
        const QString responseType = response.value(QStringLiteral("type")).toString();
        /* stop/estop 应答按 type 单独处理。以前它们和 jog 之外的错误一起落到
         * setUnavailable，于是“服务没能把停止送到总线”被显示成泛化的
         * “控制服务未就绪”，操作员看不出停止其实没送达。 */
        if (responseType == QStringLiteral("stop") || responseType == QStringLiteral("estop")) {
            const qint64 replyId = static_cast<qint64>(response.value(QStringLiteral("id")).toDouble());
            /* 先看配对结果：只有仍待确认的那条请求才允许改变界面状态。
             * 不配对的应答（迟到/重复/张冠李戴）整条忽略——晚到快 1 秒的
             * ok:true 不得把“停止未确认”翻成“已发送”，也不得提前解除锁定。 */
            if (!takePendingStop(replyId, responseType)) {
                qWarning().noquote() << "UI_STOP_ACK_STALE kind=" << responseType
                                     << "id=" << replyId;
            } else if (!response.value(QStringLiteral("ok")).toBool()) {
                const QJsonObject detail = response.value(QStringLiteral("error")).toObject();
                failStop(responseType, stopErrorText(detail.value(QStringLiteral("code")).toString(), detail));
            } else {
                qInfo().noquote() << "STOP_ACK" << responseType << "id" << replyId;
                /* 服务确认送达：解除停止失败锁定窗，就绪由随后 status 恢复。 */
                m_stopFailed = false;
                m_stopFailureTimer.stop();
                emit stopAccepted(responseType);
            }
            continue;
        }
        /* b36-c06：休眠/唤醒三条应答在此消化，不能落到下面的泛化 setUnavailable
         * ——「从站没有睡眠语义」是 #1 的预期结果，服务仍可用，不该把界面翻成
         * 「控制服务未就绪」。 */
        if (responseType == QStringLiteral("sleep_state")) {
            const QJsonObject payload = response.value(QStringLiteral("payload")).toObject();
            const QString state = payload.value(QStringLiteral("state")).toString();
            const QJsonValue silence = payload.value(QStringLiteral("silence_ms"));
            setSleepState(state, payload.value(QStringLiteral("since")).toString(),
                          silence.isDouble() ? silence.toInt() : -1);
            continue;
        }
        if (responseType == QStringLiteral("sleep") || responseType == QStringLiteral("wake")) {
            const bool isSleep = responseType == QStringLiteral("sleep");
            const qint64 replyId = static_cast<qint64>(response.value(QStringLiteral("id")).toDouble());
            const qint64 pending = isSleep ? m_pendingSleep : m_pendingWake;
            if (pending == -1 || (replyId != 0 && replyId != pending)) {
                qWarning().noquote() << "UI_SLEEP_ACK_STALE type=" << responseType
                                     << "id=" << replyId;
                continue;
            }
            m_pendingSleep = m_pendingWake = -1;
            m_sleepAckTimer.stop();
            const QJsonObject payload = response.value(QStringLiteral("payload")).toObject();
            if (!response.value(QStringLiteral("ok")).toBool()) {
                const QJsonObject detail = response.value(QStringLiteral("error")).toObject();
                const QString code = detail.value(QStringLiteral("code")).toString();
                const QString text = sleepErrorText(code, detail);
                /* 失败后以服务端回包为准：sleep 失败时服务已回到 ONLINE（#1 的
                 * E_NO_SLEEP_SEMANTICS）或进入 FAULT（wake 超时）。这里不猜，
                 * 立刻补一条 sleep_state，让徽标跟服务端一致。 */
                if (isSleep && m_sleepState == QStringLiteral("SLEEPING"))
                    setSleepState(QStringLiteral("ONLINE"), QString(), -1);
                qWarning().noquote() << "UI_SLEEP fail kind=" << responseType << "code=" << code;
                emit sleepResult(false, m_sleepState, text);
                requestSleepState();
                continue;
            }
            if (isSleep) {
                setSleepState(QStringLiteral("ASLEEP"), QString(), payload.value(QStringLiteral("silence_ms")).toInt(-1));
                emit sleepResult(true, m_sleepState, QStringLiteral("已休眠：心跳已停，从站回传已静默"));
                qInfo().noquote() << "UI_SLEEP ok silence_ms=" << payload.value(QStringLiteral("silence_ms")).toInt(-1);
            } else {
                setSleepState(QStringLiteral("ONLINE"), QString(), -1);
                emit sleepResult(true, m_sleepState, QStringLiteral("已唤醒：心跳已恢复，回传回来了"));
                qInfo().noquote() << "UI_WAKE ok first_201_ms=" << payload.value(QStringLiteral("first_201_ms")).toInt(-1);
            }
            requestSleepState();
            continue;
        }
        /* b31-c01：set_base 的应答必须在下面那条泛化 setUnavailable 之前处理掉。
         * 失败（回传过期/写盘失败）只影响这一次设基准，服务仍然可用，不能把整个
         * 界面判成“控制服务未就绪”。 */
        if (responseType == QStringLiteral("set_base")) {
            const qint64 replyId = static_cast<qint64>(response.value(QStringLiteral("id")).toDouble());
            if (m_pendingBase == -1 || (replyId != 0 && replyId != m_pendingBase)) {
                qWarning().noquote() << "UI_BASE_ACK_STALE id=" << replyId;
                continue;
            }
            m_pendingBase = -1;
            const QJsonObject payload = response.value(QStringLiteral("payload")).toObject();
            if (!response.value(QStringLiteral("ok")).toBool()) {
                const QJsonObject detail = response.value(QStringLiteral("error")).toObject();
                emit baseSetResult(false, baseErrorText(detail.value(QStringLiteral("code")).toString(), detail));
                continue;
            }
            const QJsonObject base = payload.value(QStringLiteral("base")).toObject();
            const QJsonArray angles = base.value(QStringLiteral("angles")).toArray();
            QString text = QStringLiteral("基准已设");
            if (angles.size() == 2)
                text += QStringLiteral(" A=%1° B=%2°")
                            .arg(angles.at(0).toDouble(), 0, 'f', 2)
                            .arg(angles.at(1).toDouble(), 0, 'f', 2);
            text += QStringLiteral("，已存到板端");
            qInfo().noquote() << "UI_BASE_SET ok" << text;
            emit baseStatusUpdated(base);
            emit baseSetResult(true, text);
            continue;
        }
        /* b29-c06：home / move_angle / shape_path 的回包。失败不能让就绪位翻
         * false（E_UNREACHABLE 只是“这个图形现在画不出”，服务仍可用），
         * 因此必须在这条分支里处理掉，不能落到下面的泛化 setUnavailable。 */
        if (responseType == QStringLiteral("home") || responseType == QStringLiteral("move_angle")
            || responseType == QStringLiteral("shape_path")) {
            const qint64 replyId = static_cast<qint64>(response.value(QStringLiteral("id")).toDouble());
            if (!takePendingMotion(replyId)) {
                qWarning().noquote() << "UI_MOTION_ACK_STALE type=" << responseType
                                     << "id=" << replyId;
            } else if (!response.value(QStringLiteral("ok")).toBool()) {
                const QJsonObject detail = response.value(QStringLiteral("error")).toObject();
                emit motionRejected(motionErrorText(detail.value(QStringLiteral("code")).toString(), detail));
            } else {
                const QJsonObject payload = response.value(QStringLiteral("payload")).toObject();
                emit motionAccepted(responseType, payload.value(QStringLiteral("groups")).toInt(0));
            }
            continue;
        }
        if (!response.value(QStringLiteral("ok")).toBool()) {
            const QJsonObject detail = response.value(QStringLiteral("error")).toObject();
            const QString code = detail.value(QStringLiteral("code")).toString();
            const QHash<QString, QString> descriptions = {
                {QStringLiteral("E_LEVEL"), QStringLiteral("速度档超出允许范围")},
                {QStringLiteral("E_NO_HEARTBEAT"), QStringLiteral("发送心跳未就绪")},
                {QStringLiteral("E_STALE_FEEDBACK"), QStringLiteral("电机反馈已过期")},
                {QStringLiteral("E_AXIS_FAULT"), QStringLiteral("电机轴故障，请检查")},
                {QStringLiteral("E_LIMIT"), QStringLiteral("已到运动限位")},
                {QStringLiteral("E_NOT_READY"), QStringLiteral("控制服务未就绪")}};
            const QString reason = code + QStringLiteral("：") + descriptions.value(code, detail.value(QStringLiteral("message")).toString());
            if (response.value(QStringLiteral("type")).toString() == QStringLiteral("jog") || response.value(QStringLiteral("type")).toString() == QStringLiteral("jog_hold")) emit jogRejected(reason);
            else setUnavailable(reason);
            continue;
        }
        if (response.value(QStringLiteral("type")).toString() == QStringLiteral("jog_hold")) {
            emit holdAccepted(static_cast<qint64>(response.value(QStringLiteral("id")).toDouble()));
            continue;
        }
        /* b39-c02：松手应答打点。这条应答以前落到下面的 `!= status` 直接丢掉（无副作用），
         * 现在只多打一行日志，不改状态、不发信号、不影响任何后续分支。 */
        if (response.value(QStringLiteral("type")).toString() == QStringLiteral("jog_release")) {
            const qint64 replyId = static_cast<qint64>(response.value(QStringLiteral("id")).toDouble());
            if (m_pendingRelease == replyId) m_pendingRelease = -1;
            qInfo().noquote() << QStringLiteral("TS %1 release_ack id=%2")
                                     .arg(QDateTime::currentMSecsSinceEpoch()).arg(replyId);
            continue;
        }
        if (response.value(QStringLiteral("type")).toString() != QStringLiteral("status")) continue;
        QJsonObject payload = response.value(QStringLiteral("payload")).toObject();
        /* b29-c06：status 新增字段。pose 可能为 null（无回读），此时空对象
         * 会让姿态控件回到占位；position_path.result 是服务端英文结果码。 */
        if (payload.contains(QStringLiteral("pose")))
            emit poseUpdated(payload.value(QStringLiteral("pose")).toObject());
        /* b31-c01：软件基准来源。旧服务没有该字段，缺省不发信号（界面保持
         * 「基准 —」），不把“没有字段”误显示成“默认标定值”。 */
        if (payload.contains(QStringLiteral("base")))
            emit baseStatusUpdated(payload.value(QStringLiteral("base")).toObject());
        /* b33-c04：姿态栏提示行只认这两个标志。老服务没有这些字段时视为
         * 「都不成立」（隐藏），不把「没有字段」误显示成「一切正常」的文案。
         * 只在取值变化时发一次，界面不用每 100 ms 重设同一句话。 */
        {
            const bool restored = payload.value(QStringLiteral("continuity")).toObject()
                                      .value(QStringLiteral("restored")).toBool(false);
            const bool stale = payload.value(QStringLiteral("base_stale")).toBool(false);
            if (!m_stateHintsKnown || restored != m_hintContinuityRestored
                || stale != m_hintBaseStale) {
                m_stateHintsKnown = true;
                m_hintContinuityRestored = restored;
                m_hintBaseStale = stale;
                emit baseStateHintsUpdated(restored, stale);
            }
        }
        /* b42-c01：限位提示（接近软限位/已到限位/疑似堵转）走同一条提示行。
         * 老服务没有 limit_hint 字段时保持空串，不误报。 */
        {
            const QString hint = payload.value(QStringLiteral("limit_hint")).toString().trimmed();
            if (hint != m_hintLimit) {
                m_hintLimit = hint;
                emit limitHintUpdated(hint);
            }
        }
        if (payload.contains(QStringLiteral("position_path"))) {
            const QJsonObject path = payload.value(QStringLiteral("position_path")).toObject();
            m_pathActive = path.value(QStringLiteral("active")).toBool(false);
            emit positionPathUpdated(m_pathActive, path.value(QStringLiteral("result")).toString());
        }
        const QJsonArray defaultPose = payload.value(QStringLiteral("default_pose_deg")).toArray();
        if (defaultPose.size() == 2)
            emit defaultPoseUpdated(defaultPose.at(0).toDouble(), defaultPose.at(1).toDouble());
        if (payload.value(QStringLiteral("counts_per_rev")).isDouble())
            m_countsPerRev = payload.value(QStringLiteral("counts_per_rev")).toInt();
        QJsonObject axes = payload.value(QStringLiteral("axes")).toObject();
        emit axisStatus(payload.value(QStringLiteral("feedback_fresh")).toBool(false) ? axes : QJsonObject());
        QJsonObject a = axes.value(QStringLiteral("A")).toObject();
        QJsonObject b = axes.value(QStringLiteral("B")).toObject();
        const double angle = a.value(QStringLiteral("angle_deg")).toDouble();
        const bool valid = payload.value(QStringLiteral("feedback_fresh")).toBool(false)
            && a.value(QStringLiteral("counts")).isDouble()
            && a.value(QStringLiteral("angle_deg")).isDouble()
            && qIsFinite(angle) && qAbs(angle) <= 50000.0
            && a.value(QStringLiteral("mode")).isDouble()
            && a.value(QStringLiteral("duty")).isDouble();
        /* 真服务在停止未确认期间 heartbeat_active=false，此时不能报“就绪”；
         * 旧假服务没有该字段，缺省按 true 兼容。停止失败锁定窗内同样不就绪。 */
        const bool heartbeatActive = payload.value(QStringLiteral("heartbeat_active")).toBool(true);
        m_ready = valid && heartbeatActive && !m_stopFailed && isConnected();
        if (m_ready) m_lastFeedback.restart();
        JointFeedback feedback;
        feedback.connected = isConnected(); feedback.feedbackValid = valid; feedback.ready = m_ready;
        feedback.positionCounts = valid ? qRound(angle / 360.0 * 10000.0) : 0;
        feedback.velocityCountsPerSecond = 0;
        int mode = a.value(QStringLiteral("mode")).toInt(-1);
        feedback.modeLabel = mode == 0 ? QStringLiteral("停止") : mode == 1 ? QStringLiteral("速度") : mode == 2 ? QStringLiteral("位置") : QStringLiteral("未知");
        feedback.backendLabel = QStringLiteral("CAN 服务 · A轴（等角换算）");
        emit feedbackUpdated(feedback);
        emit readinessChanged(m_ready, m_ready ? QStringLiteral("回读就绪")
                                                : (m_stopFailed ? QStringLiteral("停止未确认，运动已锁定")
                                                                : QStringLiteral("回读未就绪")));
    }
}
