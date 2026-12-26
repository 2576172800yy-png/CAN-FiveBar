#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include "jointcontroller.h"

#include <QMainWindow>
#include <QElapsedTimer>
#ifdef CAN_SERVICE_BACKEND
#include <QHash>
#include <QJsonObject>
#endif

class QResizeEvent;
class QPaintEvent;

class QLabel;
class QLineEdit;
class QPushButton;
class QButtonGroup;
class QCloseEvent;
class QComboBox;
class QDoubleSpinBox;
class QToolButton;
class TrendWidget;
class QTimer;
class PoseView;
class ServiceJointController;

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
#ifdef CAN_SERVICE_BACKEND
    /* b38-c04（v3 P1）：几何断言与画布浮层重排。
     * runGeometryAudit() 是 GEOM_* 断言的唯一实现：启动钩子 JOINT_UI_GEOMETRY=1
     * 与 tests/can-service/test_ui_p1.cpp 的 layoutAudit 用例共用同一份；
     * 返回 false 表示至少一条不达标（逐条已打印期望/实测）。 */
    bool runGeometryAudit();
    void layoutPoseOverlays();
#endif

protected:
    void closeEvent(QCloseEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
#ifdef CAN_SERVICE_BACKEND
    bool eventFilter(QObject *watched, QEvent *event) override;
#endif

private slots:
    void emergencyStop();
    void selectSimulationMode();
    void selectActualMode();
    void updateControllerReadiness(bool ready, const QString &reason);
    void updateFeedback(const JointFeedback &feedback);
#ifndef CAN_SERVICE_BACKEND
    /* 非 CAN 桌面构建保留单轴速度启动、位置显示置零与故障复位入口。 */
    void startForward();
    void startReverse();
    void resetDisplayZero();
    void resetFault();
#endif
#ifdef CAN_SERVICE_BACKEND
    /* b29-c06：示例图形、角度到位、恢复默认姿态三个入口，以及服务端新字段。 */
    void executeShapePath();
    void moveToAngle();
    void moveToDefaultPose();
    void updatePose(const QJsonObject &pose);
    void updatePositionPath(bool active, const QString &result);
    void updateDefaultPose(double angleA, double angleB);
    void updateMotionAccepted(const QString &type, int groups);
    void updateMotionRejected(const QString &reason);
    /* b31-c01：标定零点（软件基准）的二次确认与结果反馈。 */
    void confirmCalibBase();
    /* b33-c04：以默认姿态 120°/60° 重设基准（两段确认，复用 set_base 的可选角度）。 */
    void confirmRecalibDefault();
    /* b33-c04：status 的 continuity.restored / base_stale → 姿态栏固定提示行。 */
    void updateBaseStateHints(bool continuityRestored, bool baseStale);
    /* b42-c01：服务端 limit_hint（接近软限位/疑似机械限位）→ 同一条提示行。
     * 限位提示优先级最高，其次基准失效，最后才是开机续接。 */
    void updateLimitHint(const QString &hint);
    void refreshStateHint();
    void updateBaseStatus(const QJsonObject &base);
    void baseSetFinished(bool ok, const QString &text);
    void resetCalibConfirm();
    /* b36-c06：休眠/唤醒。徽标与按钮只做显示和入口，真值在服务端；
     * updateSleepUi 是唯一的渲染点，sleep 失败/唤醒超时都从这里体现。 */
    void updateSleepUi(const QString &state, const QString &since, int silenceMs);
    void onSleepResult(bool ok, const QString &state, const QString &message);
    void toggleSleep();
#endif

private:
#ifndef CAN_SERVICE_BACKEND
    qint32 requestedSpeed() const;
#endif
    QLabel *makeValueLabel(const QString &text);
    /* b36-c08（L1）：把 QSS 的字号阶梯同步写入控件字体，好让 GEOM_FONT_MIN
     * 量到的是真实字号（只靠样式表时 QWidget::font() 仍是默认字体）。 */
    void applyRevampFonts();
#ifdef CAN_SERVICE_BACKEND
    void endHold();
    /* 四个 A/B 轴方向键的可用性统一判据：实际模式 + 控制器已就绪才可按；
     * 掉线时同时 endHold()，旧按住动作立刻松开且不自动续跑。 */
    void applyAxisButtons();
    /* 示例/角度/回默认三组入口的可用性：就绪 且 无位置动作在跑。 */
    void applyTaskButtons();
    /* 只改控件启用态，不动 m_positionActive（发送后立刻上锁，等 status 决定）。 */
    void setTaskButtonsEnabled(bool enable);
    /* b36-c08（L3）：结果块/提示块。kind 决定前缀与底色：
     * 0=提示 1=执行中 2=完成 3=已撤销 4=失败。 */
    void setPathResultText(const QString &text, int kind = 0);
    /* b33-c04：两个设基准按钮共用一套两段确认流程；which 区分目标，
     * 避免「再点一次确认」的计时器/文案与另一颗按钮打架。 */
    enum BaseConfirm { NoBaseConfirm = 0, ConfirmCurrentBase = 1, ConfirmDefaultPose = 2 };
    void startBaseConfirm(BaseConfirm which);
    void clearBaseConfirm();
    /* b36-c06：休眠态（SLEEPING/ASLEEP/WAKING/FAULT）下运动入口统一置灰。
     * 判据只有一处（m_uiSleepState），徽标/按钮/置灰全从它派生。 */
    bool sleepGate() const;
    ServiceJointController *m_service = nullptr;
    QTimer *m_holdTimer = nullptr;
    QTimer *m_holdWatchdog = nullptr;
    /* b38-c10（缺陷 B）：按住硬上限。松手事件被线程卡顿拖慢或干脆丢失时，续期
     * 会一直跑到服务端租期满，实测把名义 300 ms 的按压放大到 859 ms。这里加一条
     * 界面侧绝对上限：到点无条件松开并提示，正常按住（≤上限）完全不受影响。
     * 默认 3000 ms，S16_HOLD_CAP_MS 可覆盖，夹到 [300, 30000]。 */
    QTimer *m_holdCapTimer = nullptr;
    int m_holdCapMs = 3000;
    qint64 m_holdStartedAt = 0;
    QTimer *m_axisRenderTimer = nullptr;
    QJsonObject m_pendingAxes;
    QPushButton *m_aForwardButton = nullptr;
    QPushButton *m_aReverseButton = nullptr;
    QPushButton *m_bForwardButton = nullptr;
    QPushButton *m_bReverseButton = nullptr;
    QPushButton *m_heldButton = nullptr;
    QString m_heldAxis;
    int m_heldDirection = 0;
    int m_heldLevel = 0;
    qint64 m_firstHoldId = -1;
    qint64 m_lastHoldId = -1;
    /* b34-c02：按住键的本地间隔预判。服务端仍是权威（被拒时照旧显示服务端文案），
     * 这里只是把「还要等多久」提前到按下瞬间说清楚，少一次无谓的往返。
     * m_holdReleasedAt 记每轴上一次「按住结束」的单调毫秒时刻（QDateTime 墙钟即可，
     * 与 uptime 无关；界面进程内前后一致就行）。 */
    int m_jogIntervalMs = 1000;
    QHash<QString, qint64> m_holdReleasedAt;
    /* v3 P1（b38-c04）：中栏姿态画布 + 画布内浮层。读数框/折叠键/提示条都是
     * poseView 的子控件（版式图里压在画布上），几何由 layoutPoseOverlays() 手算。 */
    PoseView *m_poseView = nullptr;
    QWidget *m_tipBox = nullptr;
    QLabel *m_tipLabel = nullptr;
    /* v3 P2（b38-c05）：底部状态栏三项常驻读数（计数/回传间隔/固件）。 */
    QLabel *m_statusCountsLabel = nullptr;
    QLabel *m_statusFeedbackLabel = nullptr;
    QLabel *m_statusFirmwareLabel = nullptr;
    /* 回传间隔计：两次新鲜 axisStatus 之间的实测毫秒数。 */
    QElapsedTimer m_feedbackTimer;
    QWidget *m_axisBoxA = nullptr;
    QWidget *m_axisBoxB = nullptr;
    QLabel *m_axisAngleA = nullptr;
    QLabel *m_axisFaultA = nullptr;
    QLabel *m_axisAngleB = nullptr;
    QLabel *m_axisFaultB = nullptr;
    QToolButton *m_aDetailToggle = nullptr;
    QToolButton *m_bDetailToggle = nullptr;
    QWidget *m_aDetailPanel = nullptr;
    QWidget *m_bDetailPanel = nullptr;
    QComboBox *m_shapeCombo = nullptr;
    QPushButton *m_shapeExecuteButton = nullptr;
    QLabel *m_shapeResultLabel = nullptr;
    QDoubleSpinBox *m_angleASpin = nullptr;
    QDoubleSpinBox *m_angleBSpin = nullptr;
    QPushButton *m_moveAngleButton = nullptr;
    QPushButton *m_homeButton = nullptr;
    QLabel *m_defaultPoseLabel = nullptr;
    bool m_positionActive = false;
    bool m_activeIsShape = false;
    int m_shapeGroups = 0;
    QString m_lastPathResult;
    /* b37-c08：结果块当前显示的是不是"终态"（完成/已撤销/失败）。受理回包可能
     * 晚于结束态到达，若用受理文案无条件覆盖，结果块会永远挂在「执行中」。 */
    bool m_resultTerminal = false;
    bool m_angleSeeded = false;
    /* b37-c05（M4）：S16_DEMO_MODE=1 启动时为 true——只影响诊断行可见性与
     * 轴角度字号，不改任何请求、报文与按钮语义。 */
    bool m_demoMode = false;
    /* b31-c01 标定零点：两次点按确认（5 s 内再点一次才发送），发送后等
     * 服务应答（3 s 超时），期间按钮与其它任务入口锁定。
     * b33-c04 起同一套流程也服务「以默认姿态重标定」，m_baseConfirm 记录
     * 当前确认的目标；两个按钮的默认文案见 defaultCalibButtonText()。 */
    QPushButton *m_calibBaseButton = nullptr;
    QPushButton *m_recalibButton = nullptr;
    QLabel *m_calibBaseLabel = nullptr;
    /* b33-c04：姿态栏固定提示行（已按关机前姿态恢复 / 基准失效）。两者都不
     * 成立时显示空文本，不隐藏整行，避免布局高度跳变。 */
    QLabel *m_stateHintLabel = nullptr;
    QString m_limitHint;
    bool m_hintContinuityRestored = false;
    bool m_hintBaseStale = false;
    /* b36-c06：顶栏休眠徽标与「休眠／唤醒」按钮；m_uiSleepState 是界面镜像
     * （UNKNOWN/ONLINE/SLEEPING/ASLEEP/WAKING/FAULT），断线时回 UNKNOWN。 */
    QLabel *m_sleepBadge = nullptr;
    QPushButton *m_sleepButton = nullptr;
    /* 初值在构造函数里置 UNKNOWN，不依赖头文件里的 QString 字面量宏。 */
    QString m_uiSleepState;
    QTimer *m_calibConfirmTimer = nullptr;
    QTimer *m_calibAckTimer = nullptr;
    BaseConfirm m_baseConfirm = NoBaseConfirm;
    bool m_calibBusy = false;
    /* 结果文案的保护窗：status 每 100 ms 刷一次基准，别把刚给出的成功/失败
     * 文案立刻覆盖成常态显示。 */
    QElapsedTimer m_baseResultTimer;
    /* 基准显示文案：确认过程中临时提示，超时/失败后回落到这里。 */
    QString m_baseStatusText;
#endif

    IJointController *m_controller;
    SimJointController *m_simController;
    RealJointController *m_realController;
    QButtonGroup *m_modeGroup;
    QLabel *m_connectionValue;
    QLabel *m_stateValue;
    QLabel *m_statuswordValue;
    QLabel *m_positionValue;
    QLabel *m_speedValue;
    QLabel *m_errorValue;
    QLabel *m_modeValue;
    QLabel *m_modeNotice;
    QPushButton *m_emergencyButton;
    QPushButton *m_simModeButton;
    QPushButton *m_actualModeButton;
    QPushButton *m_exitButton;
    TrendWidget *m_trend;
    quint16 m_lastStatusword = 0;
    quint16 m_lastDriverError = 0;
    bool m_lastFeedbackValid = false;
#ifndef CAN_SERVICE_BACKEND
    QLineEdit *m_speedInput = nullptr;
    QPushButton *m_startButton = nullptr;
    QPushButton *m_reverseButton = nullptr;
    QPushButton *m_resetButton = nullptr;
    QPushButton *m_faultResetButton = nullptr;
    qint32 m_displayZeroOffset = 0;
    qint32 m_lastPositionCounts = 0;
#endif
};

#endif