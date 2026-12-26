#ifndef SERVICEJOINTCONTROLLER_H
#define SERVICEJOINTCONTROLLER_H

#include "jointcontroller.h"
#include <QTcpSocket>
#include <QTimer>
#include <QElapsedTimer>
#include <QJsonObject>
#include <QHash>
#include <QSet>

class ServiceJointController : public IJointController
{
    Q_OBJECT
public:
    explicit ServiceJointController(QObject *parent = nullptr);
    ~ServiceJointController() override;
    void start(qint32 velocityCountsPerSecond) override;
    void stop() override;
    void emergencyStop() override;
    void resetFault() override;
    bool isReady() const override;
    bool isConnected() const;
    void activate();
    void deactivate();
    void jogAxis(const QString &axis, int direction);
    qint64 jogHold(const QString &axis, int direction, int level);
    void jogRelease(const QString &axis);

    /* b29-c06：三个位置入口。角度/counts 换算与分段全部在服务端做，界面只按
     * 协议形状发请求；回包沿用 id → 待确认表的语义，不另起一套。 */
    qint64 requestShapePath(const QString &shape, const QList<double> &sizeCm,
                            const QString &direction);
    qint64 requestMoveHome();
    qint64 requestMoveAngle(double angleA, double angleB);
    /* b31-c01：把当前「计数 + 姿态角」写成服务端软件基准（编码器 0 点）。
     * 成功后服务端回 base 对象，界面用它刷新基准显示；失败回中文原因。
     * 本入口不动电机，但要求回读就绪（服务端也会再判一次新鲜度）。
     * b33-c04：带角度重载复用同一 set_base 请求的可选 angle_a/angle_b 字段，
     * 用于「机械臂被搬动过、显示姿态已不可信」时用已知角度重建基准。 */
    qint64 requestSetBase();
    qint64 requestSetBase(double angleA, double angleB);
    /* status.counts_per_rev（3432）：服务端换算口径，界面只记录不换算。 */
    int countsPerRev() const { return m_countsPerRev; }
    /* b36-c06：休眠/唤醒三条协议（服务端 b36-c05 已上板）。界面只做显示与入口，
     * 状态机的真值在服务端；这里保留一份镜像供徽标/置灰使用，收到回包即纠正。
     * 启动与每次重连都重查 sleep_state，断线后镜像置 UNKNOWN，不沿用旧态。 */
    void requestSleep();
    void requestWake();
    void requestSleepState();
    QString sleepState() const { return m_sleepState; }
    bool sleepBlocksMotion() const;

signals:
    void axisStatus(const QJsonObject &axes);
    void jogRejected(const QString &reason);
    void holdAccepted(qint64 id);
    /* CAN 服务构建专用：停止/急停的真实结果。
     * 服务端只在至少一帧停止被驱动接受时才回 ok:true，因此界面只有在收到
     * stopAccepted 时才能说“已发送”；ok:false 或应答超时必须说“未确认”。
     * kind 取值 "stop" 或 "estop"。 */
    void stopAccepted(const QString &kind);
    void stopRejected(const QString &kind, const QString &reason);
    /* b29-c06：status 新增字段。pose 为空对象表示无回读/不可解；result 是服务端
     * 的英文结果码（reached / group_timeout / feedback_stale ...）。 */
    void poseUpdated(const QJsonObject &pose);
    void positionPathUpdated(bool active, const QString &result);
    void defaultPoseUpdated(double angleA, double angleB);
    void motionAccepted(const QString &type, int groups);
    void motionRejected(const QString &reason);
    /* b31-c01：基准相关。baseStatusUpdated 来自 status.base（每次轮询都可能来）：
     * angles=[a,b]（编码器 0 计数时的姿态角）、counts=[cA,cB]（设基准时的计数）、
     * set_at 为 ISO8601 字符串、source 为 "file" 或 "default"。 */
    void baseStatusUpdated(const QJsonObject &base);
    /* b33-c04：status 里的两个「当前状态」标志，供姿态栏固定提示行使用。
     * continuityRestored 来自 continuity.restored（开机按关机前姿态续接成功）；
     * baseStale 来自 base_stale（编码器基准失效，运动类请求会被拒）。
     * 只在取值变化时发一次，减少 100 ms 轮询带来的重绘；断线/数据无效时
     * 两者都回 false。 */
    void baseStateHintsUpdated(bool continuityRestored, bool baseStale);
    /* b42-c01：status.limit_hint 的中文短句（空串表示当前无警告）。接近软限位、
     * 已到软限位、疑似机械限位/堵转时由服务端给出；界面放进姿态栏提示行。 */
    void limitHintUpdated(const QString &hint);
    /* set_base 的应答：只有仍在待确认表里的那条才发信号；text 已是中文（成功
     * 时含实际角度），失败时是服务端原因。 */
    void baseSetResult(bool ok, const QString &text);
    /* b36-c06：休眠/唤醒状态同步。state 取 ONLINE/SLEEPING/ASLEEP/WAKING/FAULT/UNKNOWN；
     * since 是服务端给的 ISO8601（没有则空串），silenceMs 为 -1 表示未知。
     * sleepResult 是请求的终态：ok=false 时 message 已含中文原因与错误码。 */
    void sleepStateUpdated(const QString &state, const QString &since, int silenceMs);
    void sleepResult(bool ok, const QString &state, const QString &message);

private:
    void request(const QString &kind);
    void requestStop(const QString &kind);
    qint64 sendSetBase(const QJsonObject &payload);
    void failStop(const QString &kind, const QString &reason);
    void onStopAckExpired();
    void onStopFailureExpired();
    /* b36-c06：sleep/wake 的应答看门狗。休眠要等最多约 5 s（服务端静默判定
     * 1.5 s 窗口 + 心跳起停），8 s 未回按“未确认”报告，绝不假设成功。 */
    void onSleepAckExpired();
    void setSleepState(const QString &state, const QString &since, int silenceMs);
    QString sleepErrorText(const QString &code, const QJsonObject &detail) const;
    /* 三个位置入口共用的发送与待确认登记；就绪/进行中判据集中在这里。 */
    qint64 sendMotion(const QString &type, const QJsonObject &payload);
    QString motionErrorText(const QString &code, const QJsonObject &detail) const;
    QString baseErrorText(const QString &code, const QJsonObject &detail) const;
    bool takePendingMotion(qint64 id);
    /* 停止/急停应答与待确认请求的严格配对：只有 id 命中仍待确认的那条才算
     * 匹配；迟到应答不得覆盖“停止未确认”，也不得清掉同类型的新请求。 */
    bool takePendingStop(qint64 id, const QString &kind);
    QString stopErrorText(const QString &code, const QJsonObject &detail) const;
    void readResponses();
    void setUnavailable(const QString &reason);
    /* 断线自动重连：activate() 之后 m_active 为真，1 s 周期尝试重连，连上即停表。
     * 板端实况：服务被别的客户端接管（new client takes over）或服务重启后，界面
     * 原本永久停在「未连上服务」，方向键与任务卡全部变灰且无法恢复。 */
    void onReconnectTick();
    void connectToService(bool announce);
    QTcpSocket m_socket;
    QTimer m_poll;
    QElapsedTimer m_lastFeedback;
    QByteArray m_buffer;
    QHash<qint64, QString> m_pendingStops;
    QSet<qint64> m_pendingMotions;
    /* set_base 的待确认 id（-1 = 无）。约定同一时刻只允许一条未应答的设基准
     * 请求：重复发送会让「成功/失败」与操作员看到的那一次对不上。 */
    qint64 m_pendingBase = -1;
    /* b39-c02：最近一次已发出的 jog_release 的请求 id（-1 = 无）。只用于把服务端
     * 的松手应答与那次请求对上，打一行 TS release_ack 日志；不参与任何判定。 */
    qint64 m_pendingRelease = -1;
    /* b39-c03（缺陷 B 加固）：断连或写失败时松手不再静默丢弃——把轴记在这里，
     * 连上（connected 信号）时第一时间补发。集合按轴去重，同一轴重复排队只发一次；
     * 服务端对重复 release 幂等，所以补发不会带来副作用。 */
    QSet<QString> m_pendingReleases;
    void sendRelease(const QString &axis, const QString &tag);
    void flushPendingReleases();
    /* b33-c04：最近一次已发出的状态提示取值。只有变化才发信号，避免每条
     * status 都触发界面重设文案。 */
    bool m_stateHintsKnown = false;
    bool m_hintContinuityRestored = false;
    bool m_hintBaseStale = false;
    QString m_hintLimit;
    /* 服务端 position_path.active：为 true 时不允许再起示例/角度/回默认，
     * 但停止与急停永远放行（它们不走这里）。 */
    bool m_pathActive = false;
    int m_countsPerRev = 0;
    QTimer m_stopAckTimer;
    /* 停止失败后短时间内不再接受“回读就绪”：服务在停止未确认期间
     * heartbeat_active=false，界面不得把控制服务显示为可用。 */
    QTimer m_stopFailureTimer;
    /* b36-c06：休眠态镜像与在途请求。sleep/wake 是阻塞式请求（服务端要停/起
     * 心跳并等 0x201 静默），在途期间暂停 100 ms status 轮询，免得回包排长队。
     * sleep_state 每 10 次轮询（约 1 s）查一次，重连后立刻重查。 */
    QString m_sleepState = QStringLiteral("UNKNOWN");
    qint64 m_pendingSleep = -1;
    qint64 m_pendingWake = -1;
    QTimer m_sleepAckTimer;
    int m_pollTicks = 0;
    qint64 m_id = 0;
    bool m_ready = false;
    bool m_stopFailed = false;
    /* 重连状态：m_active 表示界面当前选择的是 CAN 服务后端（activate 到
     * deactivate 之间）；m_reconnectAttempts 只用于日志与「连上后不再重复弹
     * 提示」的判据。 */
    QTimer m_reconnect;
    bool m_active = false;
    int m_reconnectAttempts = 0;
};
#endif
