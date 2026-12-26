#include "mainwindow.h"
#include "trendwidget.h"
#ifdef CAN_SERVICE_BACKEND
#include "poseview.h"
#include "servicejointcontroller.h"
#include <QComboBox>
#include <QAbstractSpinBox>
#include <QTextStream>
#include <QFile>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QJsonObject>
#include <QKeyEvent>
#endif

#include <QApplication>
#include <QDebug>
#include <QEvent>
#include <QButtonGroup>
#include <QCloseEvent>
#include <QDoubleValidator>
#include <QFrame>
#include <QFontMetrics>
#include <QGridLayout>
#include <QGuiApplication>
#include <QScrollArea>
#include <QScrollBar>
#include <QScreen>
#include <QHBoxLayout>
#include <QLabel>
#include <QLayout>
#include <QLineEdit>
#include <QPainter>
#include <QPaintEvent>
#include <QPushButton>
#include <QRadioButton>
#include <QResizeEvent>
#include <QShortcut>
#include <QStatusBar>
#include <QStyle>
#include <QStringList>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QtMath>

namespace {

int uiChangeCount = 0;
void setLabelText(QLabel *label, const QString &text)
{
    if (label->text() == text) return;
    label->setText(text);
    ++uiChangeCount;
}
void setLabelStyle(QLabel *label, const QString &style)
{
    if (label->styleSheet() != style) label->setStyleSheet(style);
}

/* b37-c01：单行、超宽自动省略的 QLabel。
 * 板端只有一套中文字体 SourceHanSansCN-Regular.otf（`fc-match 'Microsoft YaHei'`
 * 回落到它），同一 px 下比微软雅黑宽；「基准」文案独占整行后，宽度仍可能被
 * 「再点一次：以 120.00°/60.00° 重设基准」这类长句超过（b37-c05 已把确认文案
 * 压到 18 汉字内，正常态不再触发省略，这条兜底只留给更长的服务端原因）。
 * QLabel 自己既不省略也不许折行，于是这里按**当前控件宽度**居中省略，完整
 * 文本留在 tooltip。做成派生类而不是「每次 setText 时算一遍」，是因为
 * 1024×600 ↔ 1280×800 切换时宽度会变，省略点必须跟着重算。
 * 宽度请求固定为 0：否则 minimumSizeHint 会按整句宽度要空间，反把中栏撑宽。 */
class ElideLabel : public QLabel
{
public:
    explicit ElideLabel(QWidget *parent = nullptr) : QLabel(parent) {}

    void setFullText(const QString &text)
    {
        if (m_full == text) {
            applyElide();
            return;
        }
        m_full = text;
        setToolTip(text);
        /* QLabel::text() 是「省略后的显示文本」；完整文案同时挂到 b37FullText
         * 动态属性上，测试与排错读全文不受省略影响。 */
        setProperty("b37FullText", text);
        applyElide();
        ++uiChangeCount;
    }
    QString fullText() const { return m_full; }
    void refreshElide() { applyElide(); }
    QSize sizeHint() const override { return QSize(0, QLabel::sizeHint().height()); }
    QSize minimumSizeHint() const override { return QSize(0, QLabel::sizeHint().height()); }

protected:
    void resizeEvent(QResizeEvent *event) override
    {
        QLabel::resizeEvent(event);
        applyElide();
    }

private:
    void applyElide()
    {
        const QFontMetrics metrics(fontMetrics());
        const int width = qMax(0, contentsRect().width());
        const QString shown = metrics.elidedText(m_full, Qt::ElideRight, width);
        if (shown != QLabel::text()) QLabel::setText(shown);
    }
    QString m_full;
};

/* b37-c01：基准文案的统一写入口——省略、tooltip、UI_REPAINT 计数都走这里。
 * 不要把 m_calibBaseLabel 再交给 setLabelText()：那会拿「省略后的显示文本」
 * 去比较/写入，长句会被整段塞回去。 */
void setCalibBaseText(QLabel *label, const QString &text)
{
    if (ElideLabel *elide = dynamic_cast<ElideLabel *>(label)) {
        elide->setFullText(text);
        return;
    }
    setLabelText(label, text);
}

bool useCompactLayout(const QSize &size)
{
#ifdef CAN_SERVICE_BACKEND
    // The CAN service build must fit the 1024x600 board panel with the two
    // axis cards on screen, so it stays dense up to 700 px of height.
    return size.height() <= 700;
#else
    return size.width() <= 1024 || size.height() <= 600;
#endif
}

#ifdef CAN_SERVICE_BACKEND
/* b34-c02：服务端点动间隔的界面侧镜像。规则必须与服务端 read_jog_interval_ms()
 * 一致：600–2000 ms 生效、越界或非整数回默认 1000 ms。服务端仍是权威——这里只用于
 * 按下瞬间的本地预判，两侧读数不一致时以服务端的 E_JOG_INTERVAL 文案为准。 */
int jogIntervalMsFromEnv()
{
    bool ok = false;
    const int value = qEnvironmentVariableIntValue("S16_JOG_INTERVAL_MS", &ok);
    if (!ok) return 1000;
    if (value < 600 || value > 2000) {
        qWarning() << "UI_JOG_INTERVAL out of range, fallback to 1000 ms:" << value;
        return 1000;
    }
    return value;
}

QString axisFaultText(int fault)
{
    if (fault == 0)
        return QStringLiteral("无");
    QStringList parts;
    if (fault & 1)
        parts.append(QStringLiteral("自停"));
    if (fault & 2)
        parts.append(QStringLiteral("归零拒"));
    if (fault & 4)
        parts.append(QStringLiteral("锁止"));
    if (fault & 8)
        parts.append(QStringLiteral("备份PWM"));
    return parts.isEmpty() ? QString::number(fault) : parts.join(QLatin1Char(' '));
}

/* b37-c05（M3）：轴卡「模式」不再只打一个整数。0/1/2 与服务端 modeLabel
 * （servicejointcontroller.cpp 的 停止/速度/位置）对齐，其余值照实显示并标未知。 */
QString axisModeText(int mode)
{
    if (mode == 0)
        return QStringLiteral("0（停止）");
    if (mode == 1)
        return QStringLiteral("1（速度）");
    if (mode == 2)
        return QStringLiteral("2（位置闭环）");
    return QStringLiteral("%1（未知）").arg(mode);
}

void applyAxisStatus(QLabel *angle, QLabel *counts, QLabel *mode,
                     QLabel *duty, QLabel *fault, const QJsonObject &axis,
                     const QString &anglePrefix = QString())
{
    const bool hasCounts = axis.value(QStringLiteral("counts")).isDouble();
    const bool hasFault = axis.value(QStringLiteral("fault")).isDouble();
    /* v3 P1（b38-c04）：角度读数带轴别前缀（「A 119.2°」），因为它现在画在
     * 画布顶部的读数框里，旁边没有「A 轴」这样的行键可以依靠。 */
    const QString angleText = hasCounts
        ? QString::number(axis.value(QStringLiteral("angle_deg")).toDouble(), 'f', 1)
              + QStringLiteral("°")
        : QStringLiteral("—");
    setLabelText(angle, anglePrefix.isEmpty() ? angleText
                                              : anglePrefix + QStringLiteral(" ") + angleText);
    setLabelText(counts, hasCounts ? QString::number(axis.value(QStringLiteral("counts")).toInt())
                              : QStringLiteral("—"));
    setLabelText(mode, axis.value(QStringLiteral("mode")).isDouble()
                      ? axisModeText(axis.value(QStringLiteral("mode")).toInt())
                      : QStringLiteral("—"));
    setLabelText(duty, axis.value(QStringLiteral("duty")).isDouble()
                      ? QString::number(axis.value(QStringLiteral("duty")).toInt()) + QStringLiteral("%")
                      : QStringLiteral("—"));
    setLabelText(fault, hasFault ? axisFaultText(axis.value(QStringLiteral("fault")).toInt())
                            : QStringLiteral("—"));
    setLabelStyle(fault, hasFault && (axis.value(QStringLiteral("fault")).toInt() & 4)
                             ? QStringLiteral("color:#C0392B") : QString());
}

/* 服务端 position_path.result 是英文结果码；界面给中文，不吞原始码。 */
QString pathResultText(const QString &code)
{
    if (code == QStringLiteral("reached"))
        return QStringLiteral("执行完成：已到达目标");
    if (code == QStringLiteral("target_already_in_band"))
        return QStringLiteral("目标已在误差内，未发帧");
    if (code == QStringLiteral("group_timeout"))
        return QStringLiteral("执行中途超时撤销，未完成");
    if (code == QStringLiteral("feedback_stale"))
        return QStringLiteral("回传过期，执行已撤销");
    if (code == QStringLiteral("feedback_fault"))
        return QStringLiteral("轴故障或回传锁止，执行已撤销");
    if (code == QStringLiteral("feedback_limit"))
        return QStringLiteral("接近位置边界，执行已撤销");
    if (code == QStringLiteral("position_step_limit"))
        return QStringLiteral("单帧指令超限，执行已撤销");
    if (code == QStringLiteral("position_send_rejected"))
        return QStringLiteral("位置帧未被驱动接受，执行已撤销");
    if (code == QStringLiteral("stopped"))
        return QStringLiteral("已停止，执行已撤销");
    if (code == QStringLiteral("disconnected"))
        return QStringLiteral("服务断开，执行已撤销");
    return code;
}

/* b36-c08（L3）：结果码 → 结果块档位。0=提示 1=执行中 2=完成 3=已撤销 4=失败。
 * 依据是操作员要不要采取动作：到达/已在误差内 = 完成；被停止/断开/回传过期
 * = 已撤销（不用管它了）；超时与各类拒绝 = 失败（要查原因）。 */
int pathResultKind(const QString &code)
{
    if (code == QStringLiteral("reached") || code == QStringLiteral("target_already_in_band"))
        return 2;
    if (code == QStringLiteral("stopped") || code == QStringLiteral("disconnected")
        || code.startsWith(QStringLiteral("feedback_"))
        || code.startsWith(QStringLiteral("position_")))
        return 3;
    if (code == QStringLiteral("group_timeout"))
        return 4;
    return 0;
}

/* b36-c06：休眠五态（+未知）的界面口径。文案与颜色集中在这里，徽标、按钮和
 * 横幅都从同一份映射取，避免三个控件各说一套。 */
QString sleepStateText(const QString &state)
{
    if (state == QStringLiteral("ONLINE")) return QStringLiteral("在线");
    if (state == QStringLiteral("SLEEPING")) return QStringLiteral("休眠中…");
    if (state == QStringLiteral("ASLEEP")) return QStringLiteral("已休眠");
    if (state == QStringLiteral("WAKING")) return QStringLiteral("唤醒中…");
    if (state == QStringLiteral("FAULT")) return QStringLiteral("故障");
    return QStringLiteral("状态未知");
}

QString sleepStateStyle(const QString &state)
{
    /* v3 P1（b38-c04）：浅色棕白——徽标是「一眼看状态」的小徽章，底色取
     * 对应语义的浅色，字色取深色，7 寸屏上不发光也不发灰。 */
    const QString base = QStringLiteral("font-size:12px;font-weight:700;border-radius:10px;"
                                        "padding:2px 8px;border:1px solid ");
    if (state == QStringLiteral("ONLINE"))
        return base + QStringLiteral("#9CCFC4;background:#EFF8F5;color:#0E6B60;");
    if (state == QStringLiteral("ASLEEP"))
        return base + QStringLiteral("#A9C3DE;background:#EFF4FA;color:#24578C;");
    if (state == QStringLiteral("FAULT"))
        return base + QStringLiteral("#E8B4AE;background:#FBEDEC;color:#A32D22;");
    if (state == QStringLiteral("SLEEPING") || state == QStringLiteral("WAKING"))
        return base + QStringLiteral("#E2CE9A;background:#FBF4E4;color:#8A6A2F;");
    return base + QStringLiteral("#E2D8C7;background:#F6F1E7;color:#8A7E6E;");
}

bool sleepStateBlocksMotion(const QString &state)
{
    return state == QStringLiteral("SLEEPING") || state == QStringLiteral("ASLEEP")
        || state == QStringLiteral("WAKING") || state == QStringLiteral("FAULT");
}

/* 休眠态的横幅文案：说清「现在点运动没用」以及下一步该做什么。 */
QString sleepBannerText(const QString &state)
{
    if (state == QStringLiteral("FAULT"))
        return QStringLiteral("休眠状态异常（故障），运动命令会被丢弃；可点「重试唤醒」");
    if (state == QStringLiteral("ASLEEP"))
        return QStringLiteral("从站已休眠，运动命令会被丢弃；点「唤醒」恢复");
    if (state == QStringLiteral("WAKING"))
        return QStringLiteral("正在唤醒从站，运动命令暂时不可用");
    return QStringLiteral("从站休眠中，运动命令会被丢弃");
}
#endif

/* b36-c08（L1）：字号阶梯。样式表负责视觉，这里把同一档字号也写到
 * QWidget::font() 上，GEOM_FONT_MIN 断言量到的因此是真实字号，而不是
 * 「Qt 默认字体碰巧够大」。两处必须同步改（见 28 号方案 §2.2 L1）。 */
void applyFontPx(QWidget *widget, int px, bool bold)
{
    if (!widget) return;
    QFont font = widget->font();
    font.setPixelSize(px);
    font.setBold(bold);
    widget->setFont(font);
}

/* b36-c08（L3）：结果块/提示块配色。三种底色与 modeNotice 同一套色，
 * 左侧 4 px 色条 + 内边距让「这是结果，不是正文」一眼可辨。 */
QString resultBlockStyle(int kind)
{
    /* v3 P1（b38-c04）：结果块五档浅色。判定口径不变（0=提示 1=执行中 2=完成
     * 3=已撤销 4=失败 -1=空态），只换配色与字号档（L5 13px；结果块在 193 px
     * 内宽会折两行，高度由 42 px 的 min-height 兜住）。 */
    QString color = QStringLiteral("#5E5548");
    QString background = QStringLiteral("#F6F1E7");
    QString border = QStringLiteral("#D9CDBA");
    if (kind == 1) {
        color = QStringLiteral("#24578C");
        background = QStringLiteral("#EFF4FA");
        border = QStringLiteral("#A9C3DE");
    } else if (kind == 2) {
        color = QStringLiteral("#0E6B60");
        background = QStringLiteral("#EFF8F5");
        border = QStringLiteral("#9CCFC4");
    } else if (kind == 3) {
        color = QStringLiteral("#8A6A2F");
        background = QStringLiteral("#FBF4E4");
        border = QStringLiteral("#E2CE9A");
    } else if (kind == 4) {
        color = QStringLiteral("#A32D22");
        background = QStringLiteral("#FBEDEC");
        border = QStringLiteral("#E8B4AE");
    } else if (kind < 0) {
        /* 空态：不画底色/色条，控件保留占位，避免行高跳变。 */
        return QStringLiteral("font-size:12px;color:#5E5548;background:transparent;"
                              "border-left:4px solid transparent;padding:0 8px;");
    }
    return QStringLiteral("font-size:12px;color:%1;background:%2;border-left:4px solid %3;"
                          "border-radius:6px;padding:0 8px;")
        .arg(color, background, border);
}

/* 结果块前缀（L3）。失败态方案里没给前缀，这里补一个「失败」并写进报告。 */
QString resultPrefix(int kind)
{
    switch (kind) {
    case 1: return QStringLiteral("【执行中】");
    case 2: return QStringLiteral("【完成】");
    case 3: return QStringLiteral("【已撤销】");
    case 4: return QStringLiteral("【失败】");
    default: return QStringLiteral("【提示】");
    }
}

/* v3 P1（b38-c04）：字号五级表（docs/UI重构方案_v3_2026-11-21.md §三·五）。
 * applyRevampFonts() 按它把字号写进控件字体，runGeometryAudit() 按它断言实测
 * 字号——两边共用一张表：样式表改了而表没改，GEOM_FONT_Lx 会立刻 FAIL，
 * 不会出现「断言和画面各说一套」。
 * L1 页面标题 22 / L2 区块标题 12–13 / L3 控件主文案 15–20 / L4 关键读数 17 /
 * L5 辅助说明 11–13。 */
struct FontLevelSpec {
    const char *name;
    int level;
    int px;
    bool bold;
};
const FontLevelSpec kFontLevels[] = {
    {"pageTitle", 1, 22, true},
    {"sectionTitle", 2, 13, true},
    {"axisCardTitle", 2, 13, true},
    {"aForwardButton", 3, 19, true},
    {"aReverseButton", 3, 19, true},
    {"bForwardButton", 3, 19, true},
    {"bReverseButton", 3, 19, true},
    {"emergencyButton", 3, 20, true},
    {"shapeExecuteButton", 3, 19, true},
    {"moveAngleButton", 3, 18, true},
    {"homeButton", 3, 17, true},
    {"calibBaseButton", 3, 15, true},
    {"recalibDefaultButton", 3, 15, true},
    {"modeButton", 3, 15, true},
    {"sleepButton", 3, 15, true},
    {"speedLevel10", 3, 15, false},
    {"speedLevel15", 3, 15, false},
    {"speedLevel25", 3, 15, false},
    {"shapeCombo", 5, 12, false},
    {"canAxisAAngle", 4, 17, true},
    {"canAxisBAngle", 4, 17, true},
    {"tipReadoutLabel", 4, 17, true},
    {"angleASpin", 4, 17, false},
    {"angleBSpin", 4, 17, false},
    {"muted", 5, 11, false},
    {"systemKey", 5, 12, false},
    {"axisKey", 5, 12, false},
    {"axisFault", 5, 12, false},
    {"readoutKey", 5, 12, false},
    {"defaultPoseLabel", 5, 12, false},
    {"calibBaseLabel", 5, 12, false},
    {"modeValue", 5, 12, false},
    {"statuswordValue", 5, 12, false},
    {"aDetailToggle", 5, 12, false},
    {"bDetailToggle", 5, 12, false},
    {"connectionValue", 5, 12, false},
    {"stateValue", 5, 12, false},
    {"shapeResultLabel", 5, 12, false},
    {"stateHintLabel", 5, 12, false},
    {"sleepBadge", 5, 12, false},
    {"modeNotice", 5, 12, false},
};
const int kFontLevelCount = int(sizeof(kFontLevels) / sizeof(kFontLevels[0]));

} // namespace

/* v3 P1（b38-c04）：浅色棕白主题。颜色规范见 docs/UI重构方案_v3_2026-11-21.md §零：
 * 页面底 #F7F3EA、卡片 #FFFDF9、描边 #E2D8C7、主文字 #2C2620、强调青 #107A6E、
 * 蓝 #2D6AA8、琥珀 #A8741A、红 #C0392B。字号与 applyRevampFonts() 的
 * kFontLevels 表一一对应（QSS 负责画、setFont 负责让 QWidget::font() 报同一个值）。 */
static QString appStyleSheet()
{
    return QStringLiteral(
        "QMainWindow,QWidget{background:#F7F3EA;color:#2C2620;"
        "font-family:'Microsoft YaHei UI','Noto Sans CJK SC','SourceHanSansCN';font-size:13px;}"
        "QWidget#controlCard,QWidget#posePanel,QWidget#taskCard{"
        "background:#FFFDF9;border:1px solid #E2D8C7;border-radius:10px;}"
        "QLabel{background:transparent;}"
        "QLabel#pageTitle{font-size:22px;font-weight:700;color:#2C2620;}"
        "QLabel#muted{font-size:11px;color:#7A6E5F;}"
        "QLabel#sectionTitle{font-size:13px;font-weight:700;color:#2C2620;}"
        "QLabel#axisCardTitle{font-size:13px;font-weight:700;color:#2C2620;}"
        "QFrame#sectionBar{background:#107A6E;border:0;border-radius:1px;}"
        "QLabel#modeNotice{background:#EDF4F1;color:#0E6B60;border:1px solid #C8DED8;"
        "border-radius:8px;padding:1px 10px;font-size:12px;}"
        "QLabel#systemKey,QLabel#axisKey,QLabel#axisFault,QLabel#readoutKey,"
        "QLabel#defaultPoseLabel,QLabel#calibBaseLabel,QLabel#modeValue,QLabel#statuswordValue"
        "{font-size:12px;color:#8A7E6E;}"
        "QLabel#connectionValue,QLabel#stateValue{font-size:12px;color:#2C2620;}"
        "QLabel#sleepBadge{font-size:12px;font-weight:700;border-radius:10px;padding:2px 8px;}"
        "QPushButton{border:1px solid #D9CDBA;border-radius:8px;background:#FFFDF9;"
        "color:#2C2620;font-size:15px;font-weight:600;}"
        "QPushButton:pressed{border:2px solid #A8741A;}"
        "QPushButton:focus{border:2px solid #2D6AA8;}"
        "QPushButton:disabled{background:#F1ECE3;color:#C0B6A6;border:1px solid #E6DECD;}"
        "QPushButton#modeButton{background:transparent;border:1px solid #E2D8C7;"
        "color:#7A6E5F;font-size:15px;font-weight:400;}"
        "QPushButton#modeButton:checked{background:#107A6E;border:1px solid #107A6E;"
        "color:#FFFDF9;font-weight:700;}"
        "QPushButton#modeButton[simMode=\"true\"]{background:transparent;border:1px solid #E2D8C7;"
        "color:#9A8E7E;font-weight:400;}"
        "QPushButton#modeButton[simMode=\"true\"]:checked{background:#107A6E;"
        "border:1px solid #107A6E;color:#FFFDF9;font-weight:700;}"
        "QPushButton#aForwardButton,QPushButton#bForwardButton{background:#EFF8F5;"
        "border:1px solid #9CCFC4;color:#0E6B60;font-size:19px;font-weight:700;}"
        "QPushButton#aForwardButton:pressed,QPushButton#bForwardButton:pressed{background:#DCEFE8;}"
        "QPushButton#aReverseButton,QPushButton#bReverseButton{background:#F1F6FC;"
        "border:1px solid #A9C3DE;color:#24578C;font-size:19px;font-weight:700;}"
        "QPushButton#aReverseButton:pressed,QPushButton#bReverseButton:pressed{background:#E1EBF6;}"
        "QPushButton#aForwardButton:disabled,QPushButton#bForwardButton:disabled,"
        "QPushButton#aReverseButton:disabled,QPushButton#bReverseButton:disabled"
        "{background:#F1ECE3;color:#C0B6A6;border:1px solid #E6DECD;}"
        "QPushButton#emergencyButton{background:#C0392B;color:#FFFDF9;"
        "border:2px solid #E8B4AE;font-size:20px;font-weight:700;}"
        "QPushButton#emergencyButton:pressed{background:#A32D22;border:2px solid #FFFDF9;}"
        "QPushButton#shapeExecuteButton{background:#107A6E;color:#FFFDF9;"
        "font-size:19px;font-weight:700;}"
        "QPushButton#shapeExecuteButton:pressed{background:#0C5E55;}"
        /* 青绿主操作键的禁用态：留一点深浅差，但明显比可点态灰（否则「执行」
         * 在未就绪时仍显得可按）。 */
        "QPushButton#shapeExecuteButton:disabled{background:#D9E6E2;"
        "border:1px solid #C8DAD5;color:#7f8994;}"
        "QPushButton#moveAngleButton{background:#EAF2FA;border:1px solid #B6CDE4;"
        "color:#2D6AA8;font-size:18px;font-weight:700;}"
        "QPushButton#moveAngleButton:disabled{background:#F1EEE8;border:1px solid #E2D8C7;"
        "color:#7f8994;}"
        "QPushButton#homeButton{background:#FBF4E4;border:1px solid #E2CE9A;"
        "color:#A8741A;font-size:17px;font-weight:700;}"
        "QPushButton#homeButton:disabled{background:#F1EEE8;border:1px solid #E2D8C7;"
        "color:#7f8994;}"
        "QPushButton#calibBaseButton,QPushButton#recalibDefaultButton{background:#FFFDF9;"
        "border:1px solid #D9CDBA;color:#3A322A;font-size:15px;font-weight:600;}"
        "QPushButton#calibBaseButton:disabled,QPushButton#recalibDefaultButton:disabled{"
        "background:#F6F1E7;border:1px solid #E6DECD;color:#7f8994;}"
        "QPushButton#sleepButton{background:#EFF6F3;border:1px solid #B7CFC9;"
        "color:#107A6E;font-size:15px;font-weight:700;border-radius:8px;}"
        "QPushButton#sleepButton:disabled{background:#F1ECE3;color:#C0B6A6;border:1px solid #E6DECD;}"
        "QPushButton#exitButton{background:#FFFDF9;border:1px solid #D9CDBA;color:#2C2620;}"
        "QLabel#tipReadoutLabel{font-size:17px;font-weight:700;color:#2C2620;}"
        "QLabel#canAxisAAngle{font-size:17px;font-weight:700;color:#107A6E;}"
        "QLabel#canAxisBAngle{font-size:17px;font-weight:700;color:#2D6AA8;}"
        "QLabel#canAxisAAngle[demoAngle=\"true\"],QLabel#canAxisBAngle[demoAngle=\"true\"]"
        "{font-size:24px;font-weight:700;}"
        "QLabel#axisKey[demoAngle=\"true\"],QLabel#axisFault[demoAngle=\"true\"]{font-size:24px;}"
        /* v3 P2：读数改成贴边胶囊（圆角 16）。描边用 §零 的卡描边色，
         * 与画布底色只差一档，远看是「浮在画布上的小标签」而不是第二张卡。 */
        "QWidget#tipReadoutBox,QWidget#axisReadoutBoxA,QWidget#axisReadoutBoxB{"
        "background:#FFFDF9;border:1px solid #E2D8C7;border-radius:16px;}"
        "QWidget#aDetailPanel,QWidget#bDetailPanel{background:#FFFDF9;"
        "border:1px solid #D9CDBA;border-radius:8px;}"
        /* 提示条底色由代码按状态给（resultBlockStyle），空态必须透明：
         * 固定底色会让画布底部出现一条没有字的米色空块。 */
        "QLabel#stateHintLabel{font-size:12px;color:#8A6A2F;padding:2px 8px;}"
        "QLabel#shapeResultLabel{font-size:12px;color:#5E5548;"
        "border-left:4px solid #D9CDBA;border-radius:6px;padding:1px 8px;}"
        "QToolButton{background:#FFFDF9;border:1px solid #D9CDBA;border-radius:8px;"
        "color:#6B6054;font-size:12px;font-weight:600;padding:0 2px;}"
        "QToolButton:checked{background:#EFF6F3;border-color:#9CCFC4;color:#0E6B60;}"
        "QLabel#shapeResultLabel{font-size:12px;color:#5E5548;"
        "border-left:4px solid #D9CDBA;border-radius:6px;padding:1px 8px;}"
        "QComboBox{background:#FFFDF9;border:1px solid #D9CDBA;border-radius:8px;"
        "padding:2px 8px;font-size:12px;color:#2C2620;}"
        "QComboBox QAbstractItemView{background:#FFFDF9;color:#2C2620;"
        "selection-background-color:#EFF6F3;selection-color:#0E6B60;}"
        "QComboBox:disabled{color:#C0B6A6;border:1px solid #E6DECD;background:#F6F1E7;}"
        "QComboBox::drop-down{border:0;width:26px;background:#F6F1E7;"
        "border-left:1px solid #E2D8C7;}"
        "QRadioButton{color:#2C2620;font-size:15px;spacing:5px;}"
        "QDoubleSpinBox{background:#FFFDF9;border:1px solid #D9CDBA;border-radius:8px;"
        "padding:1px 4px;font-size:17px;color:#2C2620;}"
        "QDoubleSpinBox:disabled{color:#C0B6A6;border:1px solid #E6DECD;background:#F6F1E7;}"
        "QStatusBar{background:#F2EDE3;color:#6B6054;font-size:12px;"
        "border-top:1px solid #E2D8C7;}"
        "QStatusBar QLabel{font-size:12px;color:#6B6054;}"
    );
}

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent),
      m_controller(nullptr),
      m_simController(new SimJointController(this)),
      m_realController(new RealJointController(this))
{
    setWindowTitle(QStringLiteral("关节旋转电机运动控制系统"));
    setMinimumSize(800, 480);
    const QScreen *screen = QGuiApplication::primaryScreen();
    const QSize preferredSize(1280, 800);
    const bool compactLayout = screen && useCompactLayout(screen->availableGeometry().size());
    /* b37-c05（M4）：答辩演示开关。只由环境变量在启动时决定，不写进任何启动
     * 脚本；未设时全部走原样（同一 ELF，两种启动）。 */
    m_demoMode = qEnvironmentVariable("S16_DEMO_MODE") == QStringLiteral("1");
    if (screen) {
        const QSize availableSize = screen->availableGeometry().size();
        resize(qMin(preferredSize.width(), availableSize.width()),
               qMin(preferredSize.height(), availableSize.height()));
    } else {
        resize(preferredSize);
    }

/* ========== v3 P1（b38-c04）：浅色棕白 · 三卡居中 ==========
     * 版式对齐 docs/mockups/ui-light-b2-final.png（方案 B）。尺寸口径见
     * docs/UI重构方案_v3_2026-11-21.md §四：可点区 ≥48×48、急停 ≥96×64、
     * 相邻可点净距 ≥8、屏边 ≥10、字号五级。本段只建控件与布局，所有行为
     * 仍走本类原有槽；不新增任何请求路径。 */
    QWidget *central = new QWidget(this);
    QVBoxLayout *root = new QVBoxLayout(central);
    root->setObjectName(QStringLiteral("rootLayout"));
    /* 屏边安全距 10（§四-2）；顶栏/横幅/三卡之间各 8。 */
    root->setContentsMargins(10, 10, 10, 10);
    /* 竖向：顶栏/横幅/三卡之间 6 px。三卡之间的距离另由 QHBoxLayout 的 8 px 保证
     * （§四 的「相邻可点净距 ≥8」按可点控件算，卡本身不是可点控件）。 */
    root->setSpacing(6);

    /* L2 区块标题：3×8 强调色竖条 + 13px。板端无粗体字形，层级靠字号与颜色。 */
    auto makeSectionHeader = [](const QString &text, QWidget *owner) {
        QWidget *row = new QWidget(owner);
        row->setObjectName(QStringLiteral("sectionHeader"));
        QHBoxLayout *rowLayout = new QHBoxLayout(row);
        rowLayout->setContentsMargins(0, 0, 0, 0);
        rowLayout->setSpacing(5);
        QFrame *bar = new QFrame(row);
        bar->setObjectName(QStringLiteral("sectionBar"));
        bar->setFixedSize(3, 8);
        bar->setAttribute(Qt::WA_StyledBackground, true);
        QLabel *label = new QLabel(text, row);
        label->setObjectName(QStringLiteral("sectionTitle"));
        rowLayout->addWidget(bar);
        rowLayout->addWidget(label);
        rowLayout->addStretch(1);
        return row;
    };

    /* ---------- 顶栏：标题 / 休眠徽标+入口 / 模拟·实际 ---------- */
    QHBoxLayout *header = new QHBoxLayout;
    header->setSpacing(8);
    QVBoxLayout *titles = new QVBoxLayout;
    titles->setSpacing(0);
    QLabel *title = new QLabel(QStringLiteral("关节电机控制台"));
    title->setObjectName(QStringLiteral("pageTitle"));
    QLabel *subtitle = new QLabel(
#ifdef CAN_SERVICE_BACKEND
        QStringLiteral("双轴运动监控"));
#else
        QStringLiteral("EtherCAT · 单轴运动监控"));
#endif
    subtitle->setObjectName(QStringLiteral("muted"));
    titles->addWidget(title);
    titles->addWidget(subtitle);
    header->addLayout(titles);
    header->addStretch(1);
    m_exitButton = new QPushButton(QStringLiteral("退出"));
    m_exitButton->setObjectName(QStringLiteral("exitButton"));
    m_exitButton->setMinimumSize(84, 48);
#ifdef CAN_SERVICE_BACKEND
    // The board console runs full screen with no window manager, and a stray
    // tap on 退出 blacked the panel until the watchdog respawned it. The widget
    // still exists (tests, shortcuts) but it is not shown to the operator.
    m_exitButton->hide();
#endif

    m_modeGroup = new QButtonGroup(this);
    m_modeGroup->setExclusive(true);
    m_simModeButton = new QPushButton(QStringLiteral("模拟模式"));
    m_actualModeButton = new QPushButton(QStringLiteral("实际模式"));
    m_simModeButton->setCheckable(true);
    m_actualModeButton->setCheckable(true);
    m_modeGroup->addButton(m_simModeButton, 0);
    m_modeGroup->addButton(m_actualModeButton, 1);
    m_simModeButton->setChecked(true);
    m_simModeButton->setObjectName(QStringLiteral("modeButton"));
    m_actualModeButton->setObjectName(QStringLiteral("modeButton"));
    /* 顶栏四颗键统一 96×48：既满足 §四 的 48×48 下限，又不再撑高标题行。 */
    m_simModeButton->setMinimumSize(96, 48);
    m_actualModeButton->setMinimumSize(96, 48);
    m_simModeButton->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    m_actualModeButton->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    /* 供 QSS 区分「模拟模式未选中=灰描边透明底」与「实际模式选中=青绿」。
     * objectName 保持 modeButton 不变：测试按它 findChildren + 按文本取按钮。 */
    m_simModeButton->setProperty("simMode", true);
#ifdef CAN_SERVICE_BACKEND
    m_uiSleepState = QStringLiteral("UNKNOWN");
    m_sleepBadge = new QLabel(sleepStateText(m_uiSleepState));
    m_sleepBadge->setObjectName(QStringLiteral("sleepBadge"));
    m_sleepBadge->setMinimumWidth(96);
    m_sleepBadge->setFixedHeight(48);
    m_sleepBadge->setAlignment(Qt::AlignCenter);
    m_sleepBadge->setStyleSheet(sleepStateStyle(m_uiSleepState));
    /* 未连服务时状态未知，但入口标题仍应说清它是干什么的（禁用态）。
     * 真正的「—」只用于既没有服务又没有语义的构建。 */
    m_sleepButton = new QPushButton(QStringLiteral("休眠"));
    m_sleepButton->setObjectName(QStringLiteral("sleepButton"));
    m_sleepButton->setMinimumSize(112, 48);
    m_sleepButton->setEnabled(false);
    /* 顶栏顺序固定为 标题/副标题 → 伸缩空档 → 徽标 → 入口 → 模拟 → 实际。 */
    header->addWidget(m_sleepBadge);
    header->addWidget(m_sleepButton);
#endif
    header->addWidget(m_simModeButton);
    header->addWidget(m_actualModeButton);
    root->addLayout(header);

    /* 横幅（能力 11 的「断线重连/状态横幅」，同时承接休眠态说明）。 */
    m_modeNotice = new QLabel;
    m_modeNotice->setObjectName(QStringLiteral("modeNotice"));
    m_modeNotice->setWordWrap(true);
    m_modeNotice->setMinimumHeight(26);
    m_modeNotice->setMaximumHeight(28);
    root->addWidget(m_modeNotice);

    /* 趋势采样对象在两种构建里都保留（CAN 构建不显示图表，但反馈仍在写样本）。 */
    m_trend = new TrendWidget(this);
    connect(m_trend, &TrendWidget::updateRequested, this, []() { ++uiChangeCount; });
#ifdef CAN_SERVICE_BACKEND
    m_trend->hide();
#endif
    if (qEnvironmentVariable("S16_UI_METRICS") == QStringLiteral("1")) {
        QTimer *metrics = new QTimer(this);
        metrics->setInterval(1000);
        connect(metrics, &QTimer::timeout, this, []() {
            static int seconds = 0;
            const int lastSecond = uiChangeCount;
            uiChangeCount = 0;
            if (++seconds % 5 == 0) qDebug().noquote() << QStringLiteral("UI_REPAINT n=%1").arg(lastSecond);
        });
        metrics->start();
    }

    /* ---------- 三卡：左＝控制簇 / 中＝实时姿态 / 右＝任务流程 ----------
     * 宽度用伸缩比重（212 : 576 : 212），1024×600 下恰好 209 / 570 / 209，
     * 画布内宽 562；1280×800 下三卡等比放大，画布继续吃到剩余空间。 */
    QHBoxLayout *body = new QHBoxLayout;
    body->setSpacing(8);

    QWidget *controlCard = new QWidget;
    controlCard->setObjectName(QStringLiteral("controlCard"));
    controlCard->setProperty("card", true);
    QVBoxLayout *controlLayout = new QVBoxLayout(controlCard);
    controlLayout->setContentsMargins(compactLayout ? 4 : 6, compactLayout ? 4 : 6,
                                      compactLayout ? 4 : 6, compactLayout ? 4 : 6);
    controlLayout->setSpacing(4);
    controlLayout->addWidget(makeSectionHeader(QStringLiteral("按住点动"), controlCard));

    QGridLayout *jogGrid = new QGridLayout;
    jogGrid->setContentsMargins(0, 0, 0, 0);
    /* 四方向键之间 8 px（§四-1：相邻可点净距 ≥8）。 */
    jogGrid->setHorizontalSpacing(8);
    jogGrid->setVerticalSpacing(8);
    auto addJogKey = [jogGrid, controlCard](QPushButton **button, const QString &text,
                                           const QString &objectName, int row, int column) {
        *button = new QPushButton(text, controlCard);
        (*button)->setObjectName(objectName);
        (*button)->setProperty("axisJog", true);
        (*button)->setMinimumSize(96, 56);
        (*button)->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        jogGrid->addWidget(*button, row, column);
    };
    addJogKey(&m_aForwardButton, QStringLiteral("A 正向"), QStringLiteral("aForwardButton"), 0, 0);
    addJogKey(&m_aReverseButton, QStringLiteral("A 反向"), QStringLiteral("aReverseButton"), 0, 1);
    addJogKey(&m_bForwardButton, QStringLiteral("B 正向"), QStringLiteral("bForwardButton"), 1, 0);
    addJogKey(&m_bReverseButton, QStringLiteral("B 反向"), QStringLiteral("bReverseButton"), 1, 1);
    jogGrid->setColumnStretch(0, 1);
    jogGrid->setColumnStretch(1, 1);
    controlLayout->addLayout(jogGrid);

    controlLayout->addWidget(makeSectionHeader(QStringLiteral("速度档"), controlCard));
    QHBoxLayout *speedLevels = new QHBoxLayout;
    speedLevels->setContentsMargins(0, 0, 0, 0);
    speedLevels->setSpacing(8);
    QButtonGroup *levelGroup = new QButtonGroup(this);
    levelGroup->setObjectName(QStringLiteral("speedLevelGroup"));
    // b42-c01：B 轴的低/中档维持占空已由实测抬到 17%/20%（静摩擦门槛约 15%），
// 界面不再标「10%/15%/25%」——那会让操作员以为占空就是百分比。三档按实际
// 速度语义显示「低速/中速/快速」，默认仍是快速（B 轴 25%）。
    for (int level : {10, 15, 25}) {
        const QString text = level == 10 ? QStringLiteral("低速")
                            : level == 15 ? QStringLiteral("中速")
                                          : QStringLiteral("快速");
        QRadioButton *radio = new QRadioButton(text, controlCard);
        radio->setObjectName(QStringLiteral("speedLevel%1").arg(level));
        radio->setToolTip(level == 10
                              ? QStringLiteral("低速：A 轴 10% / B 轴 17%（B 轴含起步补偿）")
                              : level == 15
                                    ? QStringLiteral("中速：A 轴 15% / B 轴 20%（B 轴含起步补偿）")
                                    : QStringLiteral("快速：A 轴 25% / B 轴 25%"));
        radio->setMinimumSize(60, 48);
        radio->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        levelGroup->addButton(radio, level);
        speedLevels->addWidget(radio);
        if (level == 25) radio->setChecked(true);
    }
    controlLayout->addLayout(speedLevels);

    controlLayout->addWidget(makeSectionHeader(QStringLiteral("系统"), controlCard));
    QGridLayout *statusGrid = new QGridLayout;
    statusGrid->setObjectName(QStringLiteral("statusGrid"));
    statusGrid->setContentsMargins(0, 0, 0, 0);
    statusGrid->setHorizontalSpacing(6);
    statusGrid->setVerticalSpacing(2);
    auto addStatusRow = [controlCard, statusGrid](int row, const QString &key,
                                                  const QString &objectName, QLabel **value) {
        QLabel *keyLabel = new QLabel(key, controlCard);
        keyLabel->setObjectName(QStringLiteral("systemKey"));
        *value = new QLabel(QStringLiteral("—"), controlCard);
        (*value)->setObjectName(objectName);
        (*value)->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        statusGrid->addWidget(keyLabel, row, 0);
        statusGrid->addWidget(*value, row, 1);
        statusGrid->setColumnStretch(1, 1);
        return keyLabel;
    };
    addStatusRow(0, QStringLiteral("服务"), QStringLiteral("connectionValue"), &m_connectionValue);
#ifdef CAN_SERVICE_BACKEND
    setLabelText(m_connectionValue, QStringLiteral("离线"));
#else
    setLabelText(m_connectionValue, QStringLiteral("离线"));
#endif
    addStatusRow(1, QStringLiteral("驱动"), QStringLiteral("stateValue"), &m_stateValue);
    setLabelText(m_stateValue, QStringLiteral("已停止"));
    addStatusRow(2, QStringLiteral("控制模式"), QStringLiteral("modeValue"), &m_modeValue);
    /* 状态字对操作员没有信息量（诊断看轴角的故障位与三段详情行），
     * 保留控件与文本、不占版面：test_ui_v2 仍断言它的文本是「—」。 */
    QLabel *statusWordKey = addStatusRow(3, QStringLiteral("状态字"),
                                         QStringLiteral("statuswordValue"), &m_statuswordValue);
#ifdef CAN_SERVICE_BACKEND
    statusWordKey->hide();
    m_statuswordValue->hide();
#endif
    controlLayout->addLayout(statusGrid);

    /* 「默认姿态 / 基准」两条整句读数（b33-c04 文案、b37-c08 省略兜底）。
     * v3 右卡内宽 193 px 放不下 166–192 px 的确认与失败文案，而左卡「系统」区
     * 有 70 px 竖向余量，所以这两条作为全宽系统读数放在这里（版式图把「基准」
     * 画在右卡，是本实现唯一一处刻意偏离，见报告）。 */
    m_defaultPoseLabel = new QLabel(QStringLiteral("默认姿态 —"), controlCard);
    m_defaultPoseLabel->setObjectName(QStringLiteral("defaultPoseLabel"));
    controlLayout->addWidget(m_defaultPoseLabel);
    m_calibBaseLabel = new ElideLabel;
    m_calibBaseLabel->setObjectName(QStringLiteral("calibBaseLabel"));
    m_calibBaseLabel->setProperty("b37Elide", true);
    setCalibBaseText(m_calibBaseLabel, QStringLiteral("基准 —"));
    controlLayout->addWidget(m_calibBaseLabel);

    /* 底部状态栏的三项常驻读数（§二·五-2）：计数 A/B、回传间隔、固件。
     * 用 addPermanentWidget：showMessage() 只在左区显示临时消息，不会把常驻读数
     * 挤掉，所以「系统已就绪」与三项读数可以同时在场。数据源缺失时显示「—」。 */
    if (QStatusBar *bar = statusBar()) {
        auto makeStatusField = [this, bar](const QString &objectName, const QString &text) {
            QLabel *label = new QLabel(text, bar);
            label->setObjectName(objectName);
            label->setProperty("statusField", true);
            applyFontPx(label, 12, false);
            setLabelStyle(label, QStringLiteral("color:#6B6054;padding:0 2px;"));
            bar->addPermanentWidget(label, 0);
            return label;
        };
        m_statusCountsLabel = makeStatusField(QStringLiteral("statusCountsValue"),
                                             QStringLiteral("计数 A— B—"));
        m_statusFeedbackLabel = makeStatusField(QStringLiteral("statusFeedbackValue"),
                                               QStringLiteral("回传 —"));
        m_statusFirmwareLabel = makeStatusField(QStringLiteral("statusFirmwareValue"),
                                               QStringLiteral("固件 —"));
    }

    controlLayout->addStretch(1);
    m_emergencyButton = new QPushButton(QStringLiteral("急停／停止"), controlCard);
    m_emergencyButton->setObjectName(QStringLiteral("emergencyButton"));
    m_emergencyButton->setMinimumSize(96, 64);
    m_emergencyButton->setMinimumHeight(72);
    m_emergencyButton->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    controlLayout->addWidget(m_emergencyButton);
    /* 两側卡同宽 208（左卡被 2×96+8 的点动网格锁死在这个宽度），中卡吃满余量：
     * 1024 - 2×10(边距) - 2×8(卡距) - 2×208 = 572 → 画布 566×462。 */
    controlCard->setMaximumWidth(208);
    body->addWidget(controlCard, 208);

    /* ---------- 中卡：实时姿态（画布 + 画布内浮层） ---------- */
    QWidget *posePanel = new QWidget;
    posePanel->setObjectName(QStringLiteral("posePanel"));
    posePanel->setProperty("card", true);
    QVBoxLayout *poseLayout = new QVBoxLayout(posePanel);
    /* 内边距 3：1024×600 下卡内可用 570-6=564 宽、462-6=456 高，
     * 画布实测 564×456，满足 §四 的「姿态画布 ≥562×450」。 */
    poseLayout->setContentsMargins(compactLayout ? 3 : 5, compactLayout ? 3 : 5,
                                   compactLayout ? 3 : 5, compactLayout ? 3 : 5);
    poseLayout->setSpacing(0);
    m_poseView = new PoseView(posePanel);
    /* 画布最小高留给窗口缩小时的压缩余量；1024×600 的实际高度由断言守住。 */
    m_poseView->setMinimumHeight(240);
    poseLayout->addWidget(m_poseView, 1);

    /* 读数框：父控件是 poseView，几何由 layoutPoseOverlays() 在每次尺寸变化后重算。
     * 它们不是独立卡片，而是版式图里压在画布上的那块白底浮层。 */
    m_tipBox = new QWidget(m_poseView);
    m_tipBox->setObjectName(QStringLiteral("tipReadoutBox"));
    m_tipBox->setAttribute(Qt::WA_StyledBackground, true);
    QVBoxLayout *tipLayout = new QVBoxLayout(m_tipBox);
    tipLayout->setContentsMargins(8, 2, 8, 2);
    tipLayout->setSpacing(0);
    QLabel *tipKey = new QLabel(QStringLiteral("末端 (cm)"), m_tipBox);
    tipKey->setObjectName(QStringLiteral("readoutKey"));
    m_tipLabel = new QLabel(QStringLiteral("—"), m_tipBox);
    m_tipLabel->setObjectName(QStringLiteral("tipReadoutLabel"));
    tipLayout->addWidget(tipKey);
    tipLayout->addWidget(m_tipLabel);

    auto makeAxisBox = [this](const QString &objectName, QLabel **angle, QLabel **fault) {
        QWidget *box = new QWidget(m_poseView);
        box->setObjectName(objectName);
        box->setAttribute(Qt::WA_StyledBackground, true);
        QHBoxLayout *boxLayout = new QHBoxLayout(box);
        boxLayout->setContentsMargins(8, 2, 8, 2);
        boxLayout->setSpacing(4);
        QVBoxLayout *texts = new QVBoxLayout;
        texts->setContentsMargins(0, 0, 0, 0);
        texts->setSpacing(0);
        /* 三个读数框并排，必须有轴别小标题：否则「故障 —」两框一模一样，
         * 操作员分不清哪个是 A 轴。 */
        const QString axisLetter = objectName.endsWith(QLatin1Char('A'))
                                       ? QStringLiteral("A 轴")
                                       : QStringLiteral("B 轴");
        QLabel *axisKey = new QLabel(axisLetter, box);
        axisKey->setObjectName(QStringLiteral("readoutKey"));
        *angle = new QLabel(QStringLiteral("—"), box);
        *fault = new QLabel(QStringLiteral("故障 —"), box);
        (*fault)->setObjectName(QStringLiteral("axisFault"));
        (*fault)->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        /* 轴别与故障挤一行、角度独占一行：胶囊只有 52 px 高，三行串排会把
         * 17 px 的角度行压到 24 px（GEOM_TEXT_FIT 会报裁切）。 */
        QHBoxLayout *keyRow = new QHBoxLayout;
        keyRow->setContentsMargins(0, 0, 0, 0);
        keyRow->setSpacing(6);
        keyRow->addWidget(axisKey);
        keyRow->addStretch(1);
        keyRow->addWidget(*fault);
        texts->addLayout(keyRow);
        texts->addWidget(*angle);
        boxLayout->addLayout(texts, 1);
        return box;
    };
    m_axisBoxA = makeAxisBox(QStringLiteral("axisReadoutBoxA"),
                             &m_axisAngleA, &m_axisFaultA);
    m_axisAngleA->setObjectName(QStringLiteral("canAxisAAngle"));
    m_axisAngleA->setText(QStringLiteral("A —"));
    m_axisBoxB = makeAxisBox(QStringLiteral("axisReadoutBoxB"),
                             &m_axisAngleB, &m_axisFaultB);
    m_axisAngleB->setObjectName(QStringLiteral("canAxisBAngle"));
    m_axisAngleB->setText(QStringLiteral("B —"));

    /* 收起的两段诊断（计数/模式/占空比）与两颗「详情」折叠键。 */
    m_aDetailPanel = new QWidget(m_poseView);
    m_aDetailPanel->setObjectName(QStringLiteral("aDetailPanel"));
    m_aDetailPanel->setAttribute(Qt::WA_StyledBackground, true);
    m_bDetailPanel = new QWidget(m_poseView);
    m_bDetailPanel->setObjectName(QStringLiteral("bDetailPanel"));
    m_bDetailPanel->setAttribute(Qt::WA_StyledBackground, true);
    QLabel *axisCountsA = nullptr, *axisCountsB = nullptr;
    QLabel *axisModeA = nullptr, *axisModeB = nullptr;
    QLabel *axisDutyA = nullptr, *axisDutyB = nullptr;
    {
        auto fillDetail = [](QWidget *panel, const QString &axisName, QLabel **counts,
                             QLabel **mode, QLabel **duty) {
            QGridLayout *grid = new QGridLayout(panel);
            grid->setContentsMargins(8, 4, 8, 4);
            grid->setHorizontalSpacing(8);
            grid->setVerticalSpacing(2);
            grid->setColumnStretch(1, 1);
            QLabel *title = new QLabel(axisName + QStringLiteral(" 轴详情"), panel);
            title->setObjectName(QStringLiteral("axisCardTitle"));
            grid->addWidget(title, 0, 0, 1, 2);
            auto addRow = [&grid, panel, &axisName](int row, const QString &key,
                                                    QLabel **value, const QString &suffix) {
                QLabel *keyLabel = new QLabel(key, panel);
                keyLabel->setObjectName(QStringLiteral("axisKey"));
                *value = new QLabel(QStringLiteral("—"), panel);
                (*value)->setObjectName(QStringLiteral("canAxis") + axisName + suffix);
                (*value)->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                grid->addWidget(keyLabel, row, 0);
                grid->addWidget(*value, row, 1);
            };
            addRow(1, QStringLiteral("计数"), counts, QStringLiteral("Counts"));
            addRow(2, QStringLiteral("模式"), mode, QStringLiteral("Mode"));
            addRow(3, QStringLiteral("占空比"), duty, QStringLiteral("Duty"));
        };
        fillDetail(m_aDetailPanel, QStringLiteral("A"), &axisCountsA, &axisModeA, &axisDutyA);
        fillDetail(m_bDetailPanel, QStringLiteral("B"), &axisCountsB, &axisModeB, &axisDutyB);
    }
    m_aDetailPanel->setVisible(false);
    m_bDetailPanel->setVisible(false);
    m_aDetailToggle = new QToolButton(m_poseView);
    m_aDetailToggle->setObjectName(QStringLiteral("aDetailToggle"));
    m_bDetailToggle = new QToolButton(m_poseView);
    m_bDetailToggle->setObjectName(QStringLiteral("bDetailToggle"));
    auto setupToggle = [this](QToolButton *toggle, QWidget *panel, const QString &axisName) {
        toggle->setCheckable(true);
        toggle->setText(axisName + QStringLiteral(" 详情"));
        toggle->setToolTip(QStringLiteral("展开/收起计数、模式、占空比"));
        toggle->setCursor(Qt::PointingHandCursor);
        toggle->setMinimumSize(64, 48);
        connect(toggle, &QToolButton::toggled, toggle, [toggle, panel, axisName](bool checked) {
            panel->setVisible(checked);
            toggle->setText(checked ? axisName + QStringLiteral(" 收起")
                                    : axisName + QStringLiteral(" 详情"));
        });
    };
    setupToggle(m_aDetailToggle, m_aDetailPanel, QStringLiteral("A"));
    setupToggle(m_bDetailToggle, m_bDetailPanel, QStringLiteral("B"));

    /* 姿态栏固定提示行（能力 10 的「提示条」）：画布内底部琥珀色横条。
     * 开机续接成功、基准失效时在这里说人话；两种都不成立时显示空文本，
     * 控件保留、不隐藏，避免画布区域高度跳变。 */
    m_stateHintLabel = new QLabel(m_poseView);
    m_stateHintLabel->setObjectName(QStringLiteral("stateHintLabel"));
    m_stateHintLabel->setWordWrap(true);
    m_stateHintLabel->setTextInteractionFlags(Qt::NoTextInteraction);
    setLabelStyle(m_stateHintLabel, QStringLiteral("font-size:12px;color:#8A6A2F;"));
    body->addWidget(posePanel, 576);

    /* ---------- 右卡：任务全流程 ---------- */
    QWidget *taskCard = new QWidget;
    taskCard->setObjectName(QStringLiteral("taskCard"));
    taskCard->setProperty("card", true);
    QVBoxLayout *taskLayout = new QVBoxLayout(taskCard);
    taskLayout->setContentsMargins(compactLayout ? 4 : 6, compactLayout ? 4 : 6,
                                   compactLayout ? 4 : 6, compactLayout ? 4 : 6);
    /* 右卡统一 8 px 行距：§四-1「相邻可点净距 ≥8」在 11 行表单里靠行距直接兑现，
     * 不靠在个别行插容器。为了让 460 px 装下，执行键与轨迹下拉同一行。 */
    taskLayout->setSpacing(8);
    taskLayout->addWidget(makeSectionHeader(QStringLiteral("示例轨迹"), taskCard));
    /* 「示例轨迹」下拉与「执行」同一行：左侧选轨迹、右侧执行，比两行更省高度，
     * 也让「选完就点执行」连在一起（执行键 76×48，仍满足 ≥48×48）。 */
    QHBoxLayout *shapeRow = new QHBoxLayout;
    shapeRow->setContentsMargins(0, 0, 0, 0);
    shapeRow->setSpacing(8);
    m_shapeCombo = new QComboBox;
    m_shapeCombo->setObjectName(QStringLiteral("shapeCombo"));
    m_shapeCombo->addItem(QStringLiteral("3 cm 短直线"));
    m_shapeCombo->addItem(QStringLiteral("2.5 x 1.5 cm 矩形"));
    /* 最小宽度按 7 个字符算（sizeHint 仍随内容变），否则最长条目会把右卡
     * 撑到 250 px，中卡画布就掉到 562 px 以下。 */
    m_shapeCombo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    /* 全文案可读（§二·五-3）：「2.5 x 1.5 cm 矩形」在 12 px 下约 102 px，
     * 加上箭头与内边距需要约 130 px。把「执行」收到 56 宽（仍 ≥48×48）后，
     * 下拉能拿到 135 px，就不再用省略号截断。 */
    m_shapeCombo->setMinimumContentsLength(7);
    m_shapeCombo->setMinimumWidth(120);
    m_shapeCombo->setMinimumHeight(48);
    shapeRow->addWidget(m_shapeCombo, 1);
    m_shapeExecuteButton = new QPushButton(QStringLiteral("执行"));
    m_shapeExecuteButton->setObjectName(QStringLiteral("shapeExecuteButton"));
    m_shapeExecuteButton->setMinimumSize(56, 48);
    shapeRow->addWidget(m_shapeExecuteButton);
    taskLayout->addLayout(shapeRow);
    /* 结果块：底色 + 左侧 4 px 色条 + 【前缀】；「未执行」是提示态不是错误。 */
    m_shapeResultLabel = new QLabel(QStringLiteral("【提示】未执行"));
    m_shapeResultLabel->setObjectName(QStringLiteral("shapeResultLabel"));
    m_shapeResultLabel->setWordWrap(true);
    /* 结果块最小高 42：【完成】执行完成：已到达目标式文案在 193 px 内宽
     * 会折两行，13 px 两行需 40 px，32/38 都会裁掉第二行底部。 */
    m_shapeResultLabel->setMinimumHeight(38);
    m_shapeResultLabel->setStyleSheet(resultBlockStyle(0));
    taskLayout->addWidget(m_shapeResultLabel);

    taskLayout->addWidget(makeSectionHeader(QStringLiteral("角度到位"), taskCard));
    QHBoxLayout *angleRow = new QHBoxLayout;
    /* 右侧 6 px + 卡片内边距 4 px = 距卡边 10 px，spin 箭头不贴边（§二·五-5）。 */
    angleRow->setContentsMargins(0, 0, 6, 0);
    angleRow->setSpacing(4);
    angleRow->addWidget(new QLabel(QStringLiteral("A")));
    m_angleASpin = new QDoubleSpinBox;
    m_angleASpin->setObjectName(QStringLiteral("angleASpin"));
    angleRow->addWidget(m_angleASpin, 1);
    angleRow->addWidget(new QLabel(QStringLiteral("B")));
    m_angleBSpin = new QDoubleSpinBox;
    m_angleBSpin->setObjectName(QStringLiteral("angleBSpin"));
    angleRow->addWidget(m_angleBSpin, 1);
    for (QDoubleSpinBox *spin : {m_angleASpin, m_angleBSpin}) {
        spin->setMinimumWidth(70);
        spin->setRange(-180.0, 180.0);
        spin->setSingleStep(1.0);
        spin->setDecimals(2);
        spin->setSuffix(QStringLiteral("°"));
        spin->setMinimumHeight(48);
        spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    }
    taskLayout->addLayout(angleRow);
    m_moveAngleButton = new QPushButton(QStringLiteral("到位"));
    m_moveAngleButton->setObjectName(QStringLiteral("moveAngleButton"));
    m_moveAngleButton->setMinimumHeight(48);
    taskLayout->addWidget(m_moveAngleButton);

    m_homeButton = new QPushButton(QStringLiteral("恢复默认姿态"));
    m_homeButton->setObjectName(QStringLiteral("homeButton"));
    m_homeButton->setMinimumHeight(48);
    taskLayout->addWidget(m_homeButton);

    /* 设基准两个入口：两段式确认与应答看门狗沿用原流程，这里只改尺寸与配色。 */
    m_calibBaseButton = new QPushButton(QStringLiteral("标定零点"));
    m_calibBaseButton->setObjectName(QStringLiteral("calibBaseButton"));
    m_calibBaseButton->setMinimumHeight(48);
    taskLayout->addWidget(m_calibBaseButton);
    m_recalibButton = new QPushButton(QStringLiteral("以默认姿态重标定"));
    m_recalibButton->setObjectName(QStringLiteral("recalibDefaultButton"));
    m_recalibButton->setMinimumHeight(48);
    taskLayout->addWidget(m_recalibButton);
    taskCard->setMaximumWidth(208);
    body->addWidget(taskCard, 208);

    /* EtherCAT 单轴三指标（位置显示/实际速度/驱动错误）在 CAN 构建里没有数据来源，
     * v3 版式也不再给它版面：控件继续存在（updateFeedback 仍会写它们，测试也按
     * objectName 断言它们不显示），但整块隐藏，不占三卡的任何像素。 */
    QWidget *metricsPanel = new QWidget(this);
    metricsPanel->setObjectName(QStringLiteral("metricsPanel"));
    QGridLayout *metrics = new QGridLayout(metricsPanel);
    metrics->setContentsMargins(0, 0, 0, 0);
    metrics->setHorizontalSpacing(18);
    metrics->setVerticalSpacing(2);
    auto addMetric = [metrics](const QString &name, QLabel *value, int column) {
        QLabel *label = new QLabel(name);
        label->setObjectName(QStringLiteral("muted"));
        metrics->addWidget(label, 0, column);
        metrics->addWidget(value, 1, column);
    };
    m_positionValue = makeValueLabel(QStringLiteral("0.0°"));
    m_positionValue->setObjectName(QStringLiteral("positionValue"));
    m_speedValue = makeValueLabel(QStringLiteral("0.0 rpm"));
    m_speedValue->setObjectName(QStringLiteral("speedValue"));
    m_errorValue = makeValueLabel(QStringLiteral("无故障"));
    m_errorValue->setObjectName(QStringLiteral("errorValue"));
    addMetric(QStringLiteral("位置显示"), m_positionValue, 0);
    addMetric(QStringLiteral("实际速度"), m_speedValue, 1);
    addMetric(QStringLiteral("驱动错误"), m_errorValue, 2);
#ifdef CAN_SERVICE_BACKEND
    metricsPanel->hide();
#endif

    root->addLayout(body, 1);

    m_controller = m_simController;
#ifdef CAN_SERVICE_BACKEND
    auto service = m_realController->findChild<ServiceJointController *>();
    if (service) {
        m_service = service;
        m_jogIntervalMs = jogIntervalMsFromEnv();
        m_holdTimer = new QTimer(this);
        m_holdTimer->setInterval(300);
        m_holdWatchdog = new QTimer(this);
        m_holdWatchdog->setSingleShot(true);
        m_holdWatchdog->setInterval(1200);
        connect(m_holdWatchdog, &QTimer::timeout, this, [this]() {
            endHold();
            statusBar()->showMessage(QStringLiteral("续期失败，已尝试松开；请检查服务"));
        });
        /* b38-c10（缺陷 B）：按住硬上限。c09 定性为「界面事件处理链在负载下延迟
         * release」，c08 实测名义 300 ms 按压通电 859 ms、位移越界 2.16×。松手若
         * 被卡顿拖住或丢失，只能靠界面自己兜底：到上限无条件松开并说清原因。
         * 上限只夹住"松手丢失"这种异常，长按 ≤ 上限的语义不变。 */
        m_holdCapMs = qBound(300, qEnvironmentVariableIntValue("S16_HOLD_CAP_MS") > 0
                                      ? qEnvironmentVariableIntValue("S16_HOLD_CAP_MS")
                                      : 3000,
                             30000);
        m_holdCapTimer = new QTimer(this);
        m_holdCapTimer->setSingleShot(true);
        m_holdCapTimer->setInterval(m_holdCapMs);
        connect(m_holdCapTimer, &QTimer::timeout, this, [this]() {
            if (!m_heldButton) return;
            const QString axis = m_heldAxis;
            const qint64 heldMs = m_holdStartedAt > 0
                                      ? QDateTime::currentMSecsSinceEpoch() - m_holdStartedAt : -1;
            qInfo().noquote() << "UI_HOLD cap_fire axis=" << axis << "held_ms=" << heldMs
                              << "cap_ms=" << m_holdCapMs;
            endHold();
            statusBar()->showMessage(QStringLiteral("按住已到 %1 秒上限，已自动松开；需要更长请重新按下")
                                         .arg(m_holdCapMs / 1000.0, 0, 'f', 1));
        });
        auto sendHold = [this]() {
            if (!m_heldButton) return;
            /* 就绪掉线后不得再续发 jog_hold：先松开再退出，避免“按钮已禁用但
             * 定时器还在续期”的路径（服务端会把最后一条租期跑满）。 */
            if (!m_service || !m_service->isReady()) { endHold(); return; }
            if (!m_heldButton->isDown()) { endHold(); return; }
            const qint64 id = m_service->jogHold(m_heldAxis, m_heldDirection, m_heldLevel);
            if (!m_heldButton) return;
            if (id < 0) { endHold(); return; }
            if (m_firstHoldId < 0) m_firstHoldId = id;
            m_lastHoldId = id;
        };
        connect(m_holdTimer, &QTimer::timeout, this, sendHold);
        connect(service, &ServiceJointController::holdAccepted, this, [this](qint64 id) {
            qDebug() << "UI_HOLD accepted id=" << id;
            if (m_heldButton && id >= m_firstHoldId && id <= m_lastHoldId)
                m_holdWatchdog->start();
        });
        m_axisRenderTimer = new QTimer(this);
        m_axisRenderTimer->setSingleShot(true);
        m_axisRenderTimer->setInterval(250);
        m_axisRenderTimer->setTimerType(Qt::PreciseTimer);
        connect(m_axisRenderTimer, &QTimer::timeout, this, [=]() {
            const QJsonObject axisA = m_pendingAxes.value(QStringLiteral("A")).toObject();
            const QJsonObject axisB = m_pendingAxes.value(QStringLiteral("B")).toObject();
            if (m_statusCountsLabel) {
                auto countsText = [](const QJsonObject &axis) {
                    return axis.value(QStringLiteral("counts")).isDouble()
                               ? QString::number(axis.value(QStringLiteral("counts")).toInt())
                               : QStringLiteral("—");
                };
                setLabelText(m_statusCountsLabel,
                             QStringLiteral("计数 A") + countsText(axisA)
                                 + QStringLiteral(" B") + countsText(axisB));
            }
            applyAxisStatus(m_axisAngleA, axisCountsA, axisModeA, axisDutyA, m_axisFaultA,
                            m_pendingAxes.value(QStringLiteral("A")).toObject(),
                            QStringLiteral("A"));
            applyAxisStatus(m_axisAngleB, axisCountsB, axisModeB, axisDutyB, m_axisFaultB,
                            m_pendingAxes.value(QStringLiteral("B")).toObject(),
                            QStringLiteral("B"));
        });
        connect(service, &ServiceJointController::axisStatus, this, [this](const QJsonObject &axes) {
            m_pendingAxes = axes;
            /* 回传间隔：两次新鲜轴状态之间的实测间隔（服务端 100 ms 轮询）。
             * 数据为空（feedback_fresh=false）时显示「回传 —」，不编造数字。 */
            if (m_statusFeedbackLabel) {
                const bool fresh = !axes.isEmpty();
                if (fresh && m_feedbackTimer.isValid()) {
                    setLabelText(m_statusFeedbackLabel,
                                 QStringLiteral("回传 %1 ms · %2")
                                     .arg(m_feedbackTimer.restart())
                                     .arg(QStringLiteral("正常")));
                } else if (fresh) {
                    m_feedbackTimer.start();
                    setLabelText(m_statusFeedbackLabel, QStringLiteral("回传 正常"));
                } else {
                    m_feedbackTimer.invalidate();
                    setLabelText(m_statusFeedbackLabel, QStringLiteral("回传 —"));
                }
            }
            if (!m_axisRenderTimer->isActive()) m_axisRenderTimer->start();
            /* 角度框初始值取当前回读角，只喂一次：之后不再覆盖操作员输入。 */
            if (!m_angleSeeded && axes.contains(QStringLiteral("A")) && axes.contains(QStringLiteral("B"))) {
                const QJsonObject a = axes.value(QStringLiteral("A")).toObject();
                const QJsonObject b = axes.value(QStringLiteral("B")).toObject();
                if (a.value(QStringLiteral("angle_deg")).isDouble() && b.value(QStringLiteral("angle_deg")).isDouble()) {
                    m_angleASpin->setValue(a.value(QStringLiteral("angle_deg")).toDouble());
                    m_angleBSpin->setValue(b.value(QStringLiteral("angle_deg")).toDouble());
                    m_angleSeeded = true;
                }
            }
        });
        connect(service, &ServiceJointController::jogRejected, this, [this](const QString &reason) {
            qDebug().noquote() << "UI_HOLD rejected reason=" << reason;
            endHold();
            statusBar()->showMessage(reason);
        });
        /* 只有 ok:true 的 stop/estop 应答才允许说“已发送”。ok:false 或应答
         * 超时时，把服务的诚实原因留在状态栏，同时 readinessChanged 已让
         * modeNotice 显示同一条原因（就绪位保持 false）。 */
        connect(service, &ServiceJointController::stopAccepted, this, [this](const QString &kind) {
            const QString what = kind == QStringLiteral("estop") ? QStringLiteral("急停")
                                                                 : QStringLiteral("停止");
            statusBar()->showMessage(
                QStringLiteral("已发送软件%1请求（服务已确认送达总线）；它不能替代实体急停").arg(what), 8000);
        });
        connect(service, &ServiceJointController::stopRejected, this, [this](const QString &kind, const QString &reason) {
            /* 一次停止失败只留一条 UI_STOP_REJECTED 日志，由 servicejointcontroller
             * 的 failStop/超时分支输出（那条带 kind）；这里只负责界面。 */
            Q_UNUSED(kind);
            endHold();
            statusBar()->showMessage(reason);
        });
        connect(service, &ServiceJointController::poseUpdated, this, &MainWindow::updatePose);
        connect(service, &ServiceJointController::positionPathUpdated,
                this, &MainWindow::updatePositionPath);
        connect(service, &ServiceJointController::defaultPoseUpdated,
                this, &MainWindow::updateDefaultPose);
        connect(service, &ServiceJointController::motionAccepted,
                this, &MainWindow::updateMotionAccepted);
        connect(service, &ServiceJointController::motionRejected,
                this, &MainWindow::updateMotionRejected);
        connect(service, &ServiceJointController::baseStatusUpdated,
                this, &MainWindow::updateBaseStatus);
        connect(service, &ServiceJointController::baseSetResult,
                this, &MainWindow::baseSetFinished);
        connect(service, &ServiceJointController::baseStateHintsUpdated,
                this, &MainWindow::updateBaseStateHints);
        connect(service, &ServiceJointController::limitHintUpdated,
                this, &MainWindow::updateLimitHint);
        /* b36-c06：休眠徽标与入口。sleepStateUpdated 来自 sleep_state 轮询与
         * sleep/wake 回包；sleepResult 只带请求终态（成功/失败/未确认）。 */
        connect(service, &ServiceJointController::sleepStateUpdated,
                this, &MainWindow::updateSleepUi);
        connect(service, &ServiceJointController::sleepResult,
                this, &MainWindow::onSleepResult);
        connect(m_sleepButton, &QPushButton::clicked, this, &MainWindow::toggleSleep);
        /* 离屏/无服务的视觉验证钩子：给一个初始态渲染徽标与置灰用（板端真机
         * 不设它，状态只认服务端回包）。 */
        const QString forcedSleep = qEnvironmentVariable("S16_UI_SLEEP_STATE");
        if (!forcedSleep.isEmpty()) {
            qInfo().noquote() << "UI_SLEEP_FORCED state=" << forcedSleep;
            updateSleepUi(forcedSleep.toUpper(), QString(), -1);
        }
        /* 板端抓屏钩子：S16_UI_SLEEP_AUTO=1 时，服务第一次报 ONLINE 后自动点一次
         * 「休眠」，用于无人点按的 fb0 证据（走的是按钮同一条 toggleSleep 路径）。
         * 默认不开，正常交互完全不受影响。 */
        if (qEnvironmentVariableIsSet("S16_UI_SLEEP_AUTO")) {
            auto *autoTimer = new QTimer(this);
            autoTimer->setInterval(500);
            connect(autoTimer, &QTimer::timeout, this, [this, autoTimer]() {
                if (m_uiSleepState != QStringLiteral("ONLINE")) return;
                autoTimer->stop();
                qInfo().noquote() << "UI_SLEEP_AUTO fire state=ONLINE";
                toggleSleep();
            });
            autoTimer->start();
        }
        auto bindHold = [this, levelGroup, sendHold](QPushButton *button, const QString &axis, int direction) {
            connect(button, &QPushButton::pressed, this, [=]() {
                /* b39-c02：双端时间戳打点（只加日志）。press_seen = 界面真正处理到
                 * 「按下」的时刻；它与 TS hold_sent 之差就是界面侧的发送前耗时。 */
                qInfo().noquote() << QStringLiteral("TS %1 press_seen axis=%2 dir=%3 level=%4")
                                         .arg(QDateTime::currentMSecsSinceEpoch()).arg(axis)
                                         .arg(direction).arg(levelGroup->checkedId());
                qDebug() << "UI_HOLD press axis=" << axis << "dir=" << direction << "level=" << levelGroup->checkedId();
                if (m_controller != m_realController) { statusBar()->showMessage(QStringLiteral("请先选择实际模式"), 5000); return; }
                /* 按钮在未就绪时已被 applyAxisButtons() 禁用；这里再守一道，
                 * 免得就绪位刚翻转的 100 ms 窗口里还能起一次按住。 */
                if (!m_service || !m_service->isReady()) { statusBar()->showMessage(QStringLiteral("现在不能点动：控制器未就绪（方向键已锁定）"), 5000); return; }
                if (m_heldButton) { statusBar()->showMessage(QStringLiteral("请先松开当前方向"), 5000); return; }
                /* b34-c02：本地预判服务端的点动间隔（默认 1 s，S16_JOG_INTERVAL_MS
                 * 可覆盖），按下瞬间就把「还需 N ms」说出来；放行后若服务端仍拒绝
                 * （两侧时钟/边界不完全同刻），照旧显示服务端的 E_JOG_INTERVAL 文案。 */
                const auto released = m_holdReleasedAt.constFind(axis);
                if (released != m_holdReleasedAt.constEnd()) {
                    const qint64 elapsedMs = QDateTime::currentMSecsSinceEpoch() - released.value();
                    if (elapsedMs < m_jogIntervalMs) {
                        const int remainingMs = int(m_jogIntervalMs - elapsedMs);
                        qDebug() << "UI_HOLD local interval wait axis=" << axis
                                 << "remain_ms=" << remainingMs;
                        statusBar()->showMessage(
                            QStringLiteral("按太快了：同一轴两次按住要隔 %1 秒，还需 %2 ms")
                                .arg(m_jogIntervalMs / 1000.0, 0, 'f', 1)
                                .arg(remainingMs), 5000);
                        return;
                    }
                }
                m_heldButton = button; m_heldAxis = axis; m_heldDirection = direction;
                m_heldLevel = levelGroup->checkedId();
                if (axis == QStringLiteral("A") && m_heldLevel > 15) { m_heldLevel = 15; statusBar()->showMessage(QStringLiteral("A 轴最高只能中速，已按中速执行"), 5000); }
                m_firstHoldId = m_lastHoldId = -1;
                m_holdStartedAt = QDateTime::currentMSecsSinceEpoch();
                if (m_holdCapTimer) m_holdCapTimer->start();
                m_holdWatchdog->start();
                sendHold();
                if (m_heldButton) m_holdTimer->start();
            });
            connect(button, &QPushButton::released, this, [=]() {
                /* b39-c02：released_seen = 界面处理到「松手」的时刻；与 TS release_sent
                 * 之差是界面侧的松手处理耗时（endHold 同步发 jog_release）。 */
                qInfo().noquote() << QStringLiteral("TS %1 released_seen axis=%2 dir=%3")
                                         .arg(QDateTime::currentMSecsSinceEpoch()).arg(axis).arg(direction);
                qDebug() << "UI_HOLD release axis=" << axis << "dir=" << direction << "level=" << levelGroup->checkedId();
                if (m_heldButton == button) endHold();
            });
        };
        qApp->installEventFilter(this);
        bindHold(m_aForwardButton, QStringLiteral("A"), 1);
        bindHold(m_aReverseButton, QStringLiteral("A"), -1);
        bindHold(m_bForwardButton, QStringLiteral("B"), 1);
        bindHold(m_bReverseButton, QStringLiteral("B"), -1);
    } else {
        for (QPushButton *button : {m_aForwardButton, m_aReverseButton,
                                    m_bForwardButton, m_bReverseButton})
            if (button) button->setEnabled(false);
        if (m_shapeExecuteButton) m_shapeExecuteButton->setEnabled(false);
        if (m_moveAngleButton) m_moveAngleButton->setEnabled(false);
        if (m_homeButton) m_homeButton->setEnabled(false);
        if (m_calibBaseButton) m_calibBaseButton->setEnabled(false);
        if (m_recalibButton) m_recalibButton->setEnabled(false);
    }
    connect(m_shapeExecuteButton, &QPushButton::clicked, this, &MainWindow::executeShapePath);
    connect(m_moveAngleButton, &QPushButton::clicked, this, &MainWindow::moveToAngle);
    connect(m_homeButton, &QPushButton::clicked, this, &MainWindow::moveToDefaultPose);
    /* b31-c01：两段式确认（5 s 内再点一次）与应答看门狗（3 s）。不用 QMessageBox：
     * 板端是 linuxfb 全屏无窗口管理器，模态弹窗在小屏上容易变成死角。 */
    m_calibConfirmTimer = new QTimer(this);
    m_calibConfirmTimer->setSingleShot(true);
    m_calibConfirmTimer->setInterval(5000);
    connect(m_calibConfirmTimer, &QTimer::timeout, this, &MainWindow::resetCalibConfirm);
    m_calibAckTimer = new QTimer(this);
    m_calibAckTimer->setSingleShot(true);
    m_calibAckTimer->setInterval(3000);
    connect(m_calibAckTimer, &QTimer::timeout, this, [this]() {
        if (!m_calibBusy) return;
        m_calibBusy = false;
        clearBaseConfirm();
        setCalibBaseText(m_calibBaseLabel, QStringLiteral("未收到服务应答，基准未确认"));
        statusBar()->showMessage(QStringLiteral("设基准未收到服务应答，请重试"));
        applyTaskButtons();
    });
    connect(m_calibBaseButton, &QPushButton::clicked, this, &MainWindow::confirmCalibBase);
    /* b33-c04：同一套两段确认用于「以默认姿态重标定」。 */
    connect(m_recalibButton, &QPushButton::clicked, this, &MainWindow::confirmRecalibDefault);
    if (qEnvironmentVariableIsSet("JOINT_UI_GEOMETRY")) {
        /* v3 P1（b38-c04）：几何断言的唯一实现是 runGeometryAudit()，
         * 离屏测试与这里的启动钩子共用同一份。 */
        QTimer::singleShot(700, this, [this]() { runGeometryAudit(); });
    }
#else
    m_controller = m_simController;
#endif
    setCentralWidget(central);
    statusBar()->showMessage(QStringLiteral("系统已就绪"));

#ifndef CAN_SERVICE_BACKEND
    connect(m_startButton, &QPushButton::clicked, this, &MainWindow::startForward);
    connect(m_reverseButton, &QPushButton::clicked, this, &MainWindow::startReverse);
    connect(m_resetButton, &QPushButton::clicked, this, &MainWindow::resetDisplayZero);
    connect(m_faultResetButton, &QPushButton::clicked, this, &MainWindow::resetFault);
    QShortcut *escapeShortcut = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    escapeShortcut->setContext(Qt::WindowShortcut);
    connect(escapeShortcut, &QShortcut::activated, this, &QWidget::close);
#else
    /* b29-c06：板端无窗口管理器，Esc 关窗会让面板黑屏等看门狗；CAN 构建
     * 既不建 Esc 快捷键，也在 eventFilter 里吞掉 Esc（退出按钮仍隐藏）。 */
#endif
    connect(m_emergencyButton, &QPushButton::clicked, this, &MainWindow::emergencyStop);
    connect(m_simModeButton, &QPushButton::clicked, this, &MainWindow::selectSimulationMode);
    connect(m_actualModeButton, &QPushButton::clicked, this, &MainWindow::selectActualMode);
    connect(m_exitButton, &QPushButton::clicked, this, &QWidget::close);
    connect(m_simController, &IJointController::feedbackUpdated,
            this, &MainWindow::updateFeedback);
    connect(m_realController, &IJointController::feedbackUpdated,
            this, &MainWindow::updateFeedback);
    connect(m_realController, &IJointController::readinessChanged,
            this, &MainWindow::updateControllerReadiness);

    setStyleSheet(appStyleSheet());

    #ifdef CAN_SERVICE_BACKEND
    // The board console is the only control surface: it used to open in 模拟模式
    // and every axis press answered "请先选择实际模式", which made a freshly
    // booted board look broken. Start on the real path instead.
    selectActualMode();
#else
    selectSimulationMode();
#endif
#ifdef CAN_SERVICE_BACKEND
    // Plain QWidget ignores a QSS background unless it is told to paint from the
    // style; without this the cards stayed transparent and kept stale pixels.
    for (QWidget *widget : findChildren<QWidget *>()) {
        const QString name = widget->objectName();
        if (name == QStringLiteral("controlCard") || name == QStringLiteral("posePanel")
            || name == QStringLiteral("taskCard")) {
            widget->setAttribute(Qt::WA_StyledBackground, true);
        }
    }
    /* v3 P1（b38-c04）：离屏证据钩子。只有显式设置 S16_UI_PREVIEW 时才生效，
     * 只改「显示什么」，不连服务、不发任何请求：
     *   result —— 横幅与结果块进入「已就绪 / 已到达目标」的渲染态；
     *   pose   —— 画布里注入一组固定的可解姿态（渲染样例，不是真实回传）。
     * 板端启动脚本不设它，真机行为完全不受影响。 */
    const QString preview = qEnvironmentVariable("S16_UI_PREVIEW");
    if (preview.contains(QStringLiteral("pose"))) {
        /* 渲染样例：A 50° / B 130°（上臂 2 cm、下臂 2 cm、基座间距 2 cm）的对称 V 形，
         * 末端解算 (0.00, 3.51) cm 与两个肘点距离都是 2 cm——角度与末端自洽，
         * 不会出现「画出来的臂和读数对不上」的假图。只写显示值，不装作已连接。 */
        QJsonObject pose;
        pose.insert(QStringLiteral("link_deg"), QJsonArray{50.0, 130.0});
        pose.insert(QStringLiteral("tip_cm"), QJsonArray{0.0, 3.5125});
        pose.insert(QStringLiteral("reachable"), true);
        updatePose(pose);
        setLabelText(m_axisAngleA, QStringLiteral("A 50.0°"));
        setLabelText(m_axisAngleB, QStringLiteral("B 130.0°"));
        setLabelText(m_axisFaultA, QStringLiteral("故障 无"));
        setLabelText(m_axisFaultB, QStringLiteral("故障 无"));
        if (m_angleASpin) m_angleASpin->setValue(50.0);
        if (m_angleBSpin) m_angleBSpin->setValue(130.0);
        qInfo().noquote() << "UI_PREVIEW pose=1";
    }
    if (preview.contains(QStringLiteral("result"))) {
        setLabelText(m_connectionValue, QStringLiteral("在线"));
        setLabelStyle(m_connectionValue, QStringLiteral("color:#0E6B60"));
        /* 与「在线」自洽：服务在、运动已停，所以驱动行写「已停止」而不是「未连接」。 */
        setLabelText(m_stateValue, QStringLiteral("已停止"));
        setLabelText(m_modeNotice, QStringLiteral("当前：实际模式 · 控制器已就绪"));
        setLabelStyle(m_modeNotice,
                      QStringLiteral("color:#0E6B60; background:#EDF4F1; border-color:#C8DED8;"));
        setPathResultText(pathResultText(QStringLiteral("reached")), 2);
        qInfo().noquote() << "UI_PREVIEW result=reached";
    }
    if (preview.contains(QStringLiteral("asleep"))) {
        /* 休眠态渲染样例：服务在、运动已停、驱动进入休眠。只写显示值——
         * 徽标、运动键置灰、急停仍可点都由真实的 updateSleepUi 路径产生，
         * 不是另画一套「假休眠」界面。 */
        setLabelText(m_connectionValue, QStringLiteral("在线"));
        setLabelStyle(m_connectionValue, QStringLiteral("color:#0E6B60"));
        setLabelText(m_stateValue, QStringLiteral("已停止"));
        updateSleepUi(QStringLiteral("ASLEEP"), QString(), -1);
        qInfo().noquote() << "UI_PREVIEW asleep=1";
    }
    // One forced full repaint after the layout settles: with a single-buffered
    // framebuffer a first paint that runs before the final geometry leaves
    // half-drawn garbage on the panel, which reads as "buttons are covered".
    QTimer::singleShot(1500, this, [this]() { this->repaint(); });
    /* 画布浮层几何依赖 poseView 的最终尺寸：布局稳定后再排一次，窗口 resize
     * 由 resizeEvent 接管。 */
    QTimer::singleShot(0, this, [this]() { layoutPoseOverlays(); });
    /* v3 P1（b38-c04）：离屏抓图钩子（只给离屏证据用，板端启动脚本不设它）。
     * S16_UI_SHOT=<path> 时在布局稳定后抓一张整窗图、打印尺寸并正常退出——
     * 这样三态截图不需要 TCP 服务、不需要板子，也不需要窗口管理器。 */
    const bool evidenceSize = qEnvironmentVariableIsSet("JOINT_UI_GEOMETRY")
                              || !qEnvironmentVariable("S16_UI_SHOT").isEmpty();
    if (evidenceSize) resize(1024, 600);
    const QString shotPath = qEnvironmentVariable("S16_UI_SHOT");
    if (!shotPath.isEmpty()) {
        QTimer::singleShot(900, this, [this, shotPath]() {
            const QPixmap pixmap = grab();
            const bool saved = pixmap.save(shotPath);
            qInfo().noquote() << "UI_SHOT" << shotPath << pixmap.width() << "x"
                              << pixmap.height() << (saved ? "SAVED" : "SAVE_FAILED");
            if (!saved) qWarning() << "UI_SHOT 写盘失败" << shotPath;
            QCoreApplication::exit(saved ? 0 : 1);
        });
    }
#endif
    /* b36-c08（L1）：字号阶梯在布局建完后统一落到控件字体上（含非 CAN 构建）。 */
    applyRevampFonts();
}

QLabel *MainWindow::makeValueLabel(const QString &text)
{
    QLabel *label = new QLabel(text);
    label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    return label;
}

/* v3 P1（b38-c04）：字号五级的「写进控件」那一半。样式表负责画，这里负责让
 * QWidget::font() 报同一个值——runGeometryAudit 的 GEOM_FONT_Lx 才量到真实字号，
 * 而不是「Qt 默认字体碰巧够大」。表见 kFontLevels，两处必须同时改。 */
void MainWindow::applyRevampFonts()
{
    applyFontPx(this, 13, false);
    for (int i = 0; i < kFontLevelCount; ++i) {
        const FontLevelSpec &spec = kFontLevels[i];
        const QString name = QString::fromLatin1(spec.name);
        const QList<QWidget *> targets = findChildren<QWidget *>(name);
        for (QWidget *widget : targets)
            applyFontPx(widget, spec.px, spec.bold);
    }
    if (QStatusBar *bar = statusBar())
        applyFontPx(bar, 12, false);
#ifdef CAN_SERVICE_BACKEND
    /* 演示模式（S16_DEMO_MODE=1）：诊断行（故障文字）隐藏、A/B 角度放大到 24px；
     * 「详情」入口保留——v3 §七 明确「诊断行隐藏后入口不能被一起藏掉」。 */
    if (m_demoMode) {
        for (const char *name : {"canAxisAAngle", "canAxisBAngle"}) {
            for (QLabel *label : findChildren<QLabel *>(QString::fromLatin1(name))) {
                label->setProperty("demoAngle", true);
                applyFontPx(label, 24, true);
                if (label->style()) {
                    label->style()->unpolish(label);
                    label->style()->polish(label);
                }
            }
        }
        for (QLabel *fault : findChildren<QLabel *>(QStringLiteral("axisFault")))
            fault->hide();
    }
#endif
    /* 字号落地后省略边界会变，按新字体重算一次（宽度还是 0 时由 resizeEvent 补）。 */
    if (ElideLabel *elide = dynamic_cast<ElideLabel *>(m_calibBaseLabel))
        elide->refreshElide();
}

#ifndef CAN_SERVICE_BACKEND
qint32 MainWindow::requestedSpeed() const
{
    if (!m_speedInput->hasAcceptableInput())
        return 0;
    bool ok = false;
    const qint32 value = m_speedInput->text().toInt(&ok);
    if (!ok || value < 1 || value > 20000)
        return 0;
    return value;
}
#endif

void MainWindow::selectSimulationMode()
{
#ifdef CAN_SERVICE_BACKEND
    endHold();
#endif
    if (m_controller == m_realController) {
        m_realController->deactivate();
    } else if (m_controller) {
        m_controller->stop();
    }
    m_controller = m_simController;
    m_lastStatusword = 0;
    m_lastDriverError = 0;
    m_lastFeedbackValid = false;
    m_trend->clearSamples();
    setLabelText(m_positionValue, QStringLiteral("—"));
    setLabelText(m_speedValue, QStringLiteral("—"));
    setLabelText(m_modeValue, QStringLiteral("—"));
    setLabelText(m_statuswordValue, QStringLiteral("—"));
    setLabelText(m_errorValue, QStringLiteral("等待反馈"));
    m_simModeButton->setChecked(true);
    /* b37-c05（M1a 第 3 条）：误点进模拟模式后，横幅必须一眼看出「为什么点不动、
     * 怎么回去」，所以换醒目黄字并把两个动作写在同一行。 */
    setLabelText(m_modeNotice, QStringLiteral("模拟模式：四键与任务键已锁定，点『实际模式』返回"));
    setLabelStyle(m_modeNotice, QStringLiteral("color:#ffd166; background:#3a2c10; border-color:#8a6a1e;"));
    m_emergencyButton->setEnabled(true);
#ifdef CAN_SERVICE_BACKEND
    /* 模拟模式：CAN 轴按钮没有可运动的对象，禁用；示例/角度/回默认也没有
     * 服务可执行，一并禁用。位置状态与姿态回到占位。 */
    m_positionActive = false;
    m_activeIsShape = false;
    m_shapeGroups = 0;
    m_lastPathResult.clear();
    m_shapeExecuteButton->setText(QStringLiteral("执行"));
    if (m_shapeResultLabel) setPathResultText(QStringLiteral("未执行"));
    if (m_poseView) m_poseView->clearPose();
    applyAxisButtons();
    applyTaskButtons();
#else
    m_startButton->setEnabled(true);
    m_reverseButton->setEnabled(true);
    m_faultResetButton->setEnabled(false);
#endif
    setLabelText(m_connectionValue, QStringLiteral("模拟在线"));
    setLabelStyle(m_connectionValue, QStringLiteral("color:#e8b85e"));
    setLabelText(m_stateValue, QStringLiteral("已停止"));
}

void MainWindow::selectActualMode()
{
#ifdef CAN_SERVICE_BACKEND
    endHold();
#endif
    /* 只在“模拟 → 实际”切换时先停：已经处于实际模式时再点一下“实际模式”
     * 不该重复发 stop（setupUi 与 main.cpp 各调一次，第二次会白弹停止提示）。 */
    if (m_controller && m_controller != m_realController)
        m_controller->stop();
    m_controller = m_realController;
    m_lastStatusword = 0;
    m_lastDriverError = 0;
    m_lastFeedbackValid = false;
    m_trend->clearSamples();
    setLabelText(m_positionValue, QStringLiteral("—"));
    setLabelText(m_speedValue, QStringLiteral("—"));
    setLabelText(m_modeValue, QStringLiteral("—"));
    setLabelText(m_statuswordValue, QStringLiteral("—"));
    setLabelText(m_errorValue, QStringLiteral("等待反馈"));
    m_realController->activate();
    m_actualModeButton->setChecked(true);
    /* b37-c05（M1a 第 3 条）：正常态横幅常显「当前：实际模式」，让顶栏最显眼的
     * 一行回答"我在什么状态"；后面跟锁定原因或就绪结论。 */
    setLabelText(m_modeNotice, QStringLiteral("当前：实际模式 · 未配置网卡或未连接从站，运动指令已锁定"));
    setLabelStyle(m_modeNotice, QStringLiteral("color:#A32D22; background:#FBEDEC; border-color:#E8B4AE;"));
    m_emergencyButton->setEnabled(true);
#ifdef CAN_SERVICE_BACKEND
    /* 切到实际模式时控制器通常还没连上：轴键与任务按钮先禁用，等就绪变化再放开。 */
    m_positionActive = false;
    m_activeIsShape = false;
    m_shapeGroups = 0;
    m_shapeExecuteButton->setText(QStringLiteral("执行"));
    applyAxisButtons();
    applyTaskButtons();
#else
    const bool ready = m_controller->isReady();
    m_startButton->setEnabled(ready);
    m_reverseButton->setEnabled(ready);
    m_faultResetButton->setEnabled(false);
#endif
    setLabelText(m_connectionValue, QStringLiteral("离线"));
    setLabelStyle(m_connectionValue, QStringLiteral("color:#C0392B"));
    setLabelText(m_stateValue, QStringLiteral("未连接"));
}

void MainWindow::updateControllerReadiness(bool ready, const QString &reason)
{
#ifdef CAN_SERVICE_BACKEND
    /* 就绪位每次变化都要重算四个方向键与三个任务按钮的启用态。 */
    applyAxisButtons();
    applyTaskButtons();
    /* 掉就绪时把未完成的设基准状态（确认中/等应答）收掉，别让旧文案留在屏上。 */
    if (!ready) {
        m_baseConfirm = NoBaseConfirm;
        m_calibBusy = false;
        if (m_calibConfirmTimer) m_calibConfirmTimer->stop();
        if (m_calibAckTimer) m_calibAckTimer->stop();
        clearBaseConfirm();
    }
#else
    if (m_controller == m_realController) {
        m_startButton->setEnabled(ready);
        m_reverseButton->setEnabled(ready);
        const bool connected = m_realController->isConnected();
        m_faultResetButton->setEnabled(
            connected && m_lastFeedbackValid &&
            (m_lastDriverError != 0 || (m_lastStatusword & 0x006fu) == 0x0008u));
    }
#endif
    if (sender() != m_controller || m_controller != m_realController)
        return;
    const bool connected = m_realController->isConnected();
    setLabelText(m_connectionValue, connected ? QStringLiteral("在线") : QStringLiteral("离线"));
    setLabelStyle(m_connectionValue, connected ? QStringLiteral("color:#0E6B60")
                                               : QStringLiteral("color:#C0392B"));
    setLabelText(m_modeNotice, ready ? QStringLiteral("当前：实际模式 · 控制器已就绪")
                                : QStringLiteral("当前：实际模式 · %1").arg(reason));
    /* QLabel keeps its last stylesheet when only setText() is called, so a
     * red fault banner would survive a successful fault reset. Reset the
     * palette together with the text so "ready" never looks like an error.
     */
    setLabelStyle(m_modeNotice,
        ready ? QStringLiteral("color:#0E6B60; background:#EDF4F1; border-color:#C8DED8;")
              : QStringLiteral("color:#A32D22; background:#FBEDEC; border-color:#E8B4AE;"));
#ifdef CAN_SERVICE_BACKEND
    /* b36-c06：休眠态优先于就绪横幅。从站睡着时「回读未就绪」不是重点，
     * 操作员要知道的是「现在点运动没用、以及怎么恢复」。每 100 ms 的
     * status 轮询都会走到这里，所以恢复 ONLINE 后横幅会自己回到就绪文案。 */
    if (sleepGate()) {
        setLabelText(m_modeNotice, sleepBannerText(m_uiSleepState));
        setLabelStyle(m_modeNotice,
                      QStringLiteral("color:#8A6A2F; background:#FBF4E4; border-color:#E2CE9A;"));
    }
#endif
}

#ifndef CAN_SERVICE_BACKEND
void MainWindow::startForward()
{
    const qint32 speed = requestedSpeed();
    if (speed <= 0) {
        statusBar()->showMessage(QStringLiteral("请输入 1 到 20000 之间的目标速度"), 4000);
        return;
    }
    if (!m_controller->isReady()) {
        statusBar()->showMessage(QStringLiteral("控制器未就绪，不能启动"), 4000);
        return;
    }
    m_controller->start(speed);
}

void MainWindow::startReverse()
{
    const qint32 speed = requestedSpeed();
    if (speed <= 0) {
        statusBar()->showMessage(QStringLiteral("请输入 1 到 20000 之间的目标速度"), 4000);
        return;
    }
    if (!m_controller->isReady()) {
        statusBar()->showMessage(QStringLiteral("控制器未就绪，不能启动"), 4000);
        return;
    }
    m_controller->start(-speed);
}
#endif

void MainWindow::emergencyStop()
{
#ifdef CAN_SERVICE_BACKEND
    endHold();
#endif
    if (m_controller == m_realController && !m_realController->isConnected()) {
        statusBar()->showMessage(QStringLiteral("主站未连接，软件停止请求无法送达；请使用实体急停"), 6000);
    } else if (m_controller) {
        m_controller->emergencyStop();
#ifdef CAN_SERVICE_BACKEND
        /* 只有实际模式才走 CAN 服务的应答语义：这里只报告“已请求”，真正的
         * “已发送”由 stopAccepted 显示，ok:false 由 stopRejected 给诚实原因。
         * 模拟模式没有服务可确认，沿用原文案。 */
        if (m_controller == m_realController) {
            statusBar()->showMessage(QStringLiteral("已请求软件停止，等待服务应答确认；它不能替代实体急停"), 5000);
        } else {
            statusBar()->showMessage(QStringLiteral("已发送软件停止请求；它不能替代实体急停"), 5000);
        }
#else
        statusBar()->showMessage(QStringLiteral("已发送软件停止请求；它不能替代实体急停"), 5000);
#endif
    }
}

#ifndef CAN_SERVICE_BACKEND
void MainWindow::resetFault()
{
    const bool driveFault = m_lastDriverError != 0 ||
                            (m_lastStatusword & 0x006fu) == 0x0008u;
    if (m_controller != m_realController || !m_realController->isConnected() ||
        !m_lastFeedbackValid || !driveFault) {
        statusBar()->showMessage(QStringLiteral("仅在实际模式已连接、反馈有效且状态字/错误码表明驱动器故障时可复位"), 5000);
        return;
    }
    m_controller->resetFault();
    statusBar()->showMessage(QStringLiteral("已发送一次驱动故障复位请求；复位结果以状态字和错误码为准"), 5000);
}

void MainWindow::resetDisplayZero()
{
    if (!m_controller || !m_controller->isReady()) {
        statusBar()->showMessage(QStringLiteral("设备未就绪，不能设置位置显示零点"), 4000);
        return;
    }
    m_displayZeroOffset = m_lastPositionCounts;
    m_trend->clearSamples();
    setLabelText(m_positionValue, QStringLiteral("0.0°"));
    statusBar()->showMessage(QStringLiteral("位置显示零点已更新；未复位电机编码器"), 4000);
}
#endif

void MainWindow::updateFeedback(const JointFeedback &feedback)
{
    if (sender() != m_controller)
        return;
    setLabelText(m_modeValue, feedback.feedbackValid && !feedback.modeLabel.isEmpty()
                             ? feedback.modeLabel
                             : QStringLiteral("—"));
#ifdef CAN_SERVICE_BACKEND
    /* CAN 后端从不赋值 statusword：固定显示「—」，不冒充 0x0000。 */
    setLabelText(m_statuswordValue, QStringLiteral("—"));
#else
    setLabelText(m_statuswordValue, feedback.feedbackValid
                                   ? QStringLiteral("0x%1").arg(
                                         QString::number(feedback.statusword, 16)
                                             .rightJustified(4, QLatin1Char('0')).toUpper())
                                   : QStringLiteral("—"));
#endif
    setLabelText(m_connectionValue, feedback.connected
                                   ? (m_controller == m_simController ? QStringLiteral("模拟在线")
                                                                     : QStringLiteral("在线"))
                                   : QStringLiteral("离线"));
    if (m_controller == m_realController) {
        setLabelStyle(m_connectionValue, feedback.connected ? QStringLiteral("color:#0E6B60")
                                                            : QStringLiteral("color:#C0392B"));
#ifndef CAN_SERVICE_BACKEND
        m_faultResetButton->setEnabled(
            feedback.connected && feedback.feedbackValid &&
            (feedback.errorCode != 0 ||
                                   (feedback.statusword & 0x006fu) == 0x0008u));
#endif
    }
    if (!feedback.feedbackValid) {
        m_lastStatusword = 0;
        m_lastDriverError = 0;
        m_lastFeedbackValid = false;
        setLabelText(m_positionValue, QStringLiteral("—"));
        setLabelText(m_speedValue, QStringLiteral("—"));
        setLabelText(m_errorValue, QStringLiteral("反馈无效"));
        setLabelText(m_stateValue, feedback.connected ? QStringLiteral("反馈无效")
                                                 : QStringLiteral("未连接"));
        return;
    }

#ifdef CAN_SERVICE_BACKEND
    const double degrees = static_cast<double>(feedback.positionCounts) * 360.0 / 10000.0;
#else
    m_lastPositionCounts = feedback.positionCounts;
    const qint64 relativeCounts = static_cast<qint64>(feedback.positionCounts) -
                                  static_cast<qint64>(m_displayZeroOffset);
    const double degrees = relativeCounts * 360.0 / 10000.0;
#endif
    m_lastStatusword = feedback.statusword;
    m_lastDriverError = feedback.errorCode;
    m_lastFeedbackValid = true;
    if (feedback.running) {
        setLabelText(m_stateValue, QStringLiteral("运行中"));
    } else if (feedback.motionFault || feedback.errorCode != 0 ||
               (feedback.statusword & 0x006fu) == 0x0008u) {
        setLabelText(m_stateValue, QStringLiteral("故障锁存"));
    } else if (!feedback.connected) {
        setLabelText(m_stateValue, QStringLiteral("未连接"));
    } else if (!feedback.ready) {
        setLabelText(m_stateValue, QStringLiteral("未就绪"));
    } else {
        setLabelText(m_stateValue, QStringLiteral("已停止"));
    }
    const double rpm = feedback.velocityCountsPerSecond * 60.0 / 10000.0;
    setLabelText(m_positionValue, QString::number(degrees, 'f', 1) + QStringLiteral("°"));
    setLabelText(m_speedValue, (m_controller == m_simController ? QStringLiteral("模拟 ") : QString()) +
                          QString::number(rpm, 'f', 1) + QStringLiteral(" rpm"));
    setLabelText(m_errorValue, feedback.errorCode == 0
                              ? QStringLiteral("无故障")
                              : QStringLiteral("0x%1").arg(feedback.errorCode, 4, 16, QLatin1Char('0')).toUpper());
    m_trend->addSample(degrees, rpm);
}

void MainWindow::closeEvent(QCloseEvent *event)
{
#ifdef CAN_SERVICE_BACKEND
    endHold();
#endif
    statusBar()->showMessage(QStringLiteral("正在停止控制并关闭界面"));
    m_simController->stop();
    m_realController->deactivate();
    event->accept();
}

#ifdef CAN_SERVICE_BACKEND
/* 四个方向键的唯一可用性判据：实际模式 + 控制器回读就绪。
 * 就绪掉线（心跳停、回读过期、停止未确认锁定窗内）时，四键立刻变灰并
 * endHold()——旧按住动作当场发 jog_release、停住续期计时器；恢复就绪后
 * 也不会自动重启按住，必须由新的 pressed 触发。模拟模式下 CAN 轴按钮本就
 * 不可能运动，一并禁用。 */
void MainWindow::applyAxisButtons()
{
    /* b36-c06：除就绪外还要看休眠态——SLEEPING/ASLEEP/WAKING/FAULT 期间服务端
     * 会把运动命令回 E_BUSY，界面先置灰，别让操作员白点一次。 */
    const bool ready = m_controller && m_controller == m_realController
                       && m_realController->isReady();
    const bool enable = ready && !sleepGate();
    if (!enable) endHold();
    for (QPushButton *button : {m_aForwardButton, m_aReverseButton,
                                m_bForwardButton, m_bReverseButton}) {
        if (button && button->isEnabled() != enable) button->setEnabled(enable);
    }
}

/* 示例/角度/回默认三组入口：就绪 且 没有位置动作在跑。停止与急停不走这里，
 * 任何时候都保持可发。 */
void MainWindow::applyTaskButtons()
{
    const bool ready = m_controller && m_controller == m_realController
                       && m_realController->isReady();
    setTaskButtonsEnabled(ready && !m_positionActive && !sleepGate());
}

/* b36-c06：休眠态的单一判据。徽标/按钮/置灰/横幅全从 m_uiSleepState 派生，
 * 状态真值在服务端（sleep_state 回包），这里只做显示口径。 */
bool MainWindow::sleepGate() const
{
    return sleepStateBlocksMotion(m_uiSleepState);
}

void MainWindow::setTaskButtonsEnabled(bool enable)
{
    for (QPushButton *button : {m_shapeExecuteButton, m_moveAngleButton, m_homeButton,
                                m_calibBaseButton, m_recalibButton})
        if (button && button->isEnabled() != enable) button->setEnabled(enable);
    if (m_shapeCombo && m_shapeCombo->isEnabled() != enable) m_shapeCombo->setEnabled(enable);
    for (QDoubleSpinBox *spin : {m_angleASpin, m_angleBSpin})
        if (spin && spin->isEnabled() != enable) spin->setEnabled(enable);
}

/* b36-c06：休眠徽标、按钮与运动闸门的唯一渲染点。state 来自服务端
 * sleep_state / sleep / wake 回包，离屏验证钩子 S16_UI_SLEEP_STATE 也走这里，
 * 保证截图口径与真机一致。传入非法值按 UNKNOWN 处理，不把未知态画成在线。 */
void MainWindow::updateSleepUi(const QString &state, const QString &since, int silenceMs)
{
    Q_UNUSED(since);
    Q_UNUSED(silenceMs);
    const QString next = state.trimmed().toUpper();
    m_uiSleepState = next.isEmpty() ? QStringLiteral("UNKNOWN") : next;
    if (m_sleepBadge) {
        setLabelText(m_sleepBadge, sleepStateText(m_uiSleepState));
        setLabelStyle(m_sleepBadge, sleepStateStyle(m_uiSleepState));
    }
    if (m_sleepButton) {
        /* 状态未知（未连服务）时也显示「休眠」：按钮内容说明动作，禁用状态
         * 说明现在点不了，比一个「—」诚实也好懂。 */
        QString text = QStringLiteral("休眠");
        if (m_uiSleepState == QStringLiteral("ONLINE")) text = QStringLiteral("休眠");
        else if (m_uiSleepState == QStringLiteral("SLEEPING")) text = QStringLiteral("休眠中…");
        else if (m_uiSleepState == QStringLiteral("ASLEEP")) text = QStringLiteral("唤醒");
        else if (m_uiSleepState == QStringLiteral("WAKING")) text = QStringLiteral("唤醒中…");
        else if (m_uiSleepState == QStringLiteral("FAULT")) text = QStringLiteral("重试唤醒");
        if (m_sleepButton->text() != text) m_sleepButton->setText(text);
        /* 过渡态（SLEEPING/WAKING）禁用自己，避免连点造成第二次阻塞请求；
         * ASLEEP 必须保持可点，否则没有唤醒出口。 */
        const bool transition = m_uiSleepState == QStringLiteral("SLEEPING")
                             || m_uiSleepState == QStringLiteral("WAKING");
        const bool actionable = m_uiSleepState == QStringLiteral("ONLINE")
                             || m_uiSleepState == QStringLiteral("ASLEEP")
                             || m_uiSleepState == QStringLiteral("FAULT");
        const bool enable = actionable && !transition && m_service && m_service->isConnected();
        if (m_sleepButton->isEnabled() != enable) m_sleepButton->setEnabled(enable);
    }
    if (sleepGate()) {
        setLabelText(m_modeNotice, sleepBannerText(m_uiSleepState));
        setLabelStyle(m_modeNotice,
                      QStringLiteral("color:#8A6A2F; background:#FBF4E4; border-color:#E2CE9A;"));
    }
    applyAxisButtons();
    applyTaskButtons();
    ++uiChangeCount;
}

/* sleep/wake 请求的终态。失败时（#1 的 E_NO_SLEEP_SEMANTICS、运动中的 E_BUSY、
 * 唤醒超时）把服务端原因放进状态栏，徽标已按回包纠正，不在这里编造成功。 */
void MainWindow::onSleepResult(bool ok, const QString &state, const QString &message)
{
    const QString next = state.trimmed().toUpper();
    if (!next.isEmpty() && next != m_uiSleepState)
        updateSleepUi(next, QString(), -1);
    statusBar()->showMessage(message, ok ? 8000 : 0);
    qInfo().noquote() << "UI_SLEEP_RESULT ok=" << ok << "state=" << m_uiSleepState
                      << "msg=" << message;
}

void MainWindow::toggleSleep()
{
    if (!m_service || !m_service->isConnected()) {
        statusBar()->showMessage(QStringLiteral("未连上服务，无法休眠或唤醒"), 6000);
        return;
    }
    if (m_uiSleepState == QStringLiteral("ONLINE")) {
        qInfo().noquote() << "UI_SLEEP_BUTTON action=sleep";
        m_service->requestSleep();
    } else if (m_uiSleepState == QStringLiteral("ASLEEP")
               || m_uiSleepState == QStringLiteral("FAULT")) {
        qInfo().noquote() << "UI_SLEEP_BUTTON action=wake";
        m_service->requestWake();
    } else {
        statusBar()->showMessage(QStringLiteral("休眠/唤醒进行中，请稍候"), 5000);
    }
}

void MainWindow::setPathResultText(const QString &text, int kind)
{
    if (!m_shapeResultLabel) return;
    /* b36-c08（L3）：结果块统一挂前缀 + 三档底色。前缀只是视觉标签，正文
     * 原样保留（测试断言「执行完成」这类子串仍成立）。 */
    setLabelText(m_shapeResultLabel, resultPrefix(kind) + text);
    m_shapeResultLabel->setStyleSheet(resultBlockStyle(kind));
}

void MainWindow::executeShapePath()
{
    if (!m_service || !m_service->isReady()) {
        statusBar()->showMessage(QStringLiteral("控制器未就绪，示例轨迹不可执行"), 5000);
        return;
    }
    if (m_positionActive) {
        statusBar()->showMessage(QStringLiteral("正在跑图形/到位（执行中），等它结束，或先按『急停／停止』"), 5000);
        return;
    }
    const bool rect = m_shapeCombo->currentIndex() == 1;
    const QString shape = rect ? QStringLiteral("rect") : QStringLiteral("line");
    const QList<double> size = rect ? QList<double>{2.5, 1.5} : QList<double>{3.0, 0.0};
    m_lastPathResult.clear();
    m_resultTerminal = false;
    if (m_service->requestShapePath(shape, size, QStringLiteral("right")) < 0)
        return;
    m_activeIsShape = true;
    m_shapeGroups = 0;
    m_shapeExecuteButton->setText(QStringLiteral("图形执行中（等待受理）"));
    setPathResultText(QStringLiteral("已发送示例请求，等待服务受理"), 1);
    setTaskButtonsEnabled(false);
}

void MainWindow::moveToAngle()
{
    if (!m_service || !m_service->isReady()) {
        statusBar()->showMessage(QStringLiteral("控制器未就绪，角度指令不可执行"), 5000);
        return;
    }
    if (m_positionActive) {
        statusBar()->showMessage(QStringLiteral("正在跑图形/到位（执行中），等它结束，或先按『急停／停止』"), 5000);
        return;
    }
    const double angleA = m_angleASpin->value();
    const double angleB = m_angleBSpin->value();
    m_lastPathResult.clear();
    m_resultTerminal = false;
    if (m_service->requestMoveAngle(angleA, angleB) < 0)
        return;
    m_activeIsShape = false;
    m_shapeGroups = 0;
    setPathResultText(QStringLiteral("已发送角度到位请求：A %1° / B %2°")
                                    .arg(angleA, 0, 'f', 1).arg(angleB, 0, 'f', 1), 1);
    setTaskButtonsEnabled(false);
}

void MainWindow::moveToDefaultPose()
{
    if (!m_service || !m_service->isReady()) {
        statusBar()->showMessage(QStringLiteral("控制器未就绪，不能恢复默认姿态"), 5000);
        return;
    }
    if (m_positionActive) {
        statusBar()->showMessage(QStringLiteral("正在跑图形/到位（执行中），等它结束，或先按『急停／停止』"), 5000);
        return;
    }
    m_lastPathResult.clear();
    m_resultTerminal = false;
    if (m_service->requestMoveHome() < 0)
        return;
    m_activeIsShape = false;
    m_shapeGroups = 0;
    setPathResultText(QStringLiteral("已发送恢复默认姿态请求"), 1);
    setTaskButtonsEnabled(false);
}

void MainWindow::updatePose(const QJsonObject &pose)
{
    if (!m_poseView) return;
    if (pose.isEmpty()) {
        m_poseView->clearPose();
        if (m_tipLabel) setLabelText(m_tipLabel, QStringLiteral("—"));
        return;
    }
    m_poseView->setPoseObject(pose);
    /* v3 P1（b38-c04）：末端坐标（能力 9）画在画布左上的读数框里，
     * 与臂形同一批数据；tip_cm 为 null 表示不可解，此时显示「—」。 */
    if (m_tipLabel) {
        const QJsonArray tip = pose.value(QStringLiteral("tip_cm")).toArray();
        if (tip.size() == 2 && tip.at(0).isDouble() && tip.at(1).isDouble())
            setLabelText(m_tipLabel, QStringLiteral("%1, %2")
                                         .arg(tip.at(0).toDouble(), 0, 'f', 2)
                                         .arg(tip.at(1).toDouble(), 0, 'f', 2));
        else
            setLabelText(m_tipLabel, QStringLiteral("—"));
    }
}

void MainWindow::updatePositionPath(bool active, const QString &result)
{
    m_positionActive = active;
    if (active) {
        /* b37-c08：路径一开始就清掉上一轮的结果码。否则连做两次同一个图形时，
         * 第二次的 reached 会与上次相同而被下面的去重判断吞掉，结果块永远停在
         * 「执行中」（板端复现：2.5×1.5 cm 矩形跑完两轮后提示一直显示执行中）。 */
        m_lastPathResult.clear();
        m_resultTerminal = false;
        if (m_activeIsShape) {
            m_shapeExecuteButton->setText(
                m_shapeGroups > 0
                    ? QStringLiteral("图形执行中（共 %1 组）").arg(m_shapeGroups)
                    : QStringLiteral("图形执行中"));
        }
    } else {
        /* 路径结束（或根本没起路径）：按钮文案回到「执行」，由 applyTaskButtons
         * 按最新就绪态决定是否可点。 */
        m_shapeExecuteButton->setText(QStringLiteral("执行"));
    }
    if (!result.isEmpty() && result != m_lastPathResult) {
        m_lastPathResult = result;
        m_resultTerminal = true;
        const QString text = pathResultText(result);
        /* b38-c10（缺陷 A）：三条位置通路（示例图形 / 角度到位 / 回默认姿态）共用
         * 同一块结果区，但终态以前只给图形分支写结果块，非图形分支只丢一句 8 s
         * 就消失的状态栏消息——面板就永远停在受理时那句「恢复默认姿态已受理」，
         * 服务侧明明已经 reason=reached（c09 板端实测：shots/home-final.png）。
         * 现在三条通路都写结果块；非图形通路另在状态栏留一条，便于不需要抬头的
         * 现场确认。 */
        setPathResultText(text, pathResultKind(result));
        if (!m_activeIsShape) statusBar()->showMessage(text, 8000);
    }
    applyTaskButtons();
}

void MainWindow::updateDefaultPose(double angleA, double angleB)
{
    setLabelText(m_defaultPoseLabel, QStringLiteral("默认姿态 %1° / %2°")
                                         .arg(angleA, 0, 'f', 2).arg(angleB, 0, 'f', 2));
}

void MainWindow::updateMotionAccepted(const QString &type, int groups)
{
    m_activeIsShape = type == QStringLiteral("shape_path");
    m_shapeGroups = groups;
    if (groups == 0) {
        /* already_in_band：服务端未起路径，不会再收到 active=true。 */
        if (m_activeIsShape) {
            m_shapeExecuteButton->setText(QStringLiteral("执行"));
            setPathResultText(QStringLiteral("目标已在误差内，未发帧"), 2);
        }
        applyTaskButtons();
        return;
    }
    if (m_activeIsShape && m_positionActive) {
        /* 只有 status 已把路径标成进行中才改按钮文案；回包晚于结束态时不能
         * 把「执行」又变回「执行中」。 */
        m_shapeExecuteButton->setText(QStringLiteral("图形执行中（共 %1 组）").arg(groups));
    }
    /* b37-c08：受理回包可能晚于结束态（服务端先跑完再回包）。这时若仍无条件写
     * 「已受理」，会覆盖刚显示的结果/完成态，界面就挂在「执行中」永远不动。
     * 结果块已是终态时不回退；新一轮请求会由各入口把 m_resultTerminal 清掉。 */
    if (!m_resultTerminal) {
        if (m_activeIsShape) {
            setPathResultText(QStringLiteral("服务已受理示例图形，共 %1 组；完成后显示结果").arg(groups), 1);
        } else if (type == QStringLiteral("home")) {
            setPathResultText(QStringLiteral("恢复默认姿态已受理"), 1);
        } else {
            setPathResultText(QStringLiteral("角度到位已受理"), 1);
        }
    }
    applyTaskButtons();
}

void MainWindow::updateMotionRejected(const QString &reason)
{
    /* 不把 m_positionActive 清零：被拒的可能是“已有位置动作在跑”时的新请求，
     * 真正的路径状态只由 status.position_path 决定。 */
    if (!m_positionActive && m_shapeExecuteButton)
        m_shapeExecuteButton->setText(QStringLiteral("执行"));
    setPathResultText(reason, 4);
    /* b36-c08（L4）：运动被拒是错误类——状态栏留到下一次成功/状态变化为止，
     * 不再 12 s 自动消失（手感上「刚报完错就没了」最误事）。 */
    statusBar()->showMessage(reason);
    applyTaskButtons();
}

/* b31-c01：「标定零点」两段式确认。第一次点按只改文案并起 5 s 计时，第二次才
 * 真发请求——设基准会改掉整条姿态映射，误触一次就得重新标定，所以不给单击直发。
 * 机械臂不会动：服务端只把「当前计数 + 当前姿态角」写成基准并落盘。
 * b33-c04：「以默认姿态重标定」共用同一流程，目标换成 payload 里固定的
 * angle_a=120 / angle_b=60（协议仍是 set_base，只是带上 b32-c05 起的可选角度）。 */
void MainWindow::confirmCalibBase()
{
    startBaseConfirm(ConfirmCurrentBase);
}

void MainWindow::confirmRecalibDefault()
{
    startBaseConfirm(ConfirmDefaultPose);
}

void MainWindow::clearBaseConfirm()
{
    if (m_calibBaseButton) m_calibBaseButton->setText(QStringLiteral("标定零点"));
    if (m_recalibButton) m_recalibButton->setText(QStringLiteral("以默认姿态重标定"));
}

void MainWindow::startBaseConfirm(BaseConfirm which)
{
    if (!m_service || !m_service->isReady()) {
        statusBar()->showMessage(QStringLiteral("控制器未就绪，不能设基准"), 5000);
        return;
    }
    if (m_calibBusy) return;
    if (m_baseConfirm != which) {
        /* 另一颗按钮（或没在确认）→ 这次只进入确认态，5 s 内再点同一颗才发送。
         * 换目标时把另一颗按钮文案复位，屏幕上始终只有一颗在「再点一次确认」。 */
        clearBaseConfirm();
        m_baseConfirm = which;
        if (which == ConfirmDefaultPose) {
            if (m_recalibButton) m_recalibButton->setText(QStringLiteral("再点一次确认"));
            setCalibBaseText(m_calibBaseLabel,
                         QStringLiteral("再点一次：120.00°/60.00° 设基准"));
        } else {
            if (m_calibBaseButton) m_calibBaseButton->setText(QStringLiteral("再点一次确认"));
            setCalibBaseText(m_calibBaseLabel, QStringLiteral("再点一次：把当前姿态设为编码器零点"));
        }
        setLabelStyle(m_calibBaseLabel, QStringLiteral("font-size:13px;color:#8A6A2F;"));
        m_calibConfirmTimer->start();
        return;
    }
    m_calibConfirmTimer->stop();
    m_baseConfirm = NoBaseConfirm;
    m_calibBusy = true;
    if (which == ConfirmDefaultPose) {
        if (m_recalibButton) m_recalibButton->setText(QStringLiteral("正在设基准…"));
        if (m_calibBaseButton) m_calibBaseButton->setText(QStringLiteral("标定零点"));
    } else {
        if (m_calibBaseButton) m_calibBaseButton->setText(QStringLiteral("正在设基准…"));
        if (m_recalibButton) m_recalibButton->setText(QStringLiteral("以默认姿态重标定"));
    }
    const qint64 id = which == ConfirmDefaultPose
                          ? m_service->requestSetBase(120.0, 60.0)
                          : m_service->requestSetBase();
    if (id < 0) return;  // 同步失败已由 baseSetFinished 收尾
    setTaskButtonsEnabled(false);
    m_calibAckTimer->start();
}

/* b33-c04：status 的 continuity.restored / base_stale → 姿态栏固定提示行。
     * base_stale 优先：基准失效比「续接成功」更急，操作员要先重标定才能继续运动。
     * 两者都不成立时显示空文本（控件保留，避免行高跳变）。 */
void MainWindow::updateBaseStateHints(bool continuityRestored, bool baseStale)
{
    m_hintContinuityRestored = continuityRestored;
    m_hintBaseStale = baseStale;
    refreshStateHint();
}

void MainWindow::updateLimitHint(const QString &hint)
{
    m_limitHint = hint.trimmed();
    refreshStateHint();
}

/* b42-c01：一条提示行同时承载「限位/基准/续接」三类信息，按急迫程度取最高：
 * 一旦服务端报了接近软限位或疑似机械限位，就压过基准失效和开机续接提示，
 * 因为这时继续按同一方向会立刻被拒；反向退出始终允许。 */
void MainWindow::refreshStateHint()
{
    if (!m_stateHintLabel) return;
    /* b36-c08（L3）：提示行也做成「块」：左侧 4 px 色条 + 底色 + 【提示】前缀，
     * 与结果块同一套视觉。空态不画底色，只保留占位高度。 */
    if (!m_limitHint.isEmpty()) {
        setLabelText(m_stateHintLabel, QStringLiteral("【限位】") + m_limitHint);
        m_stateHintLabel->setStyleSheet(resultBlockStyle(4));
    } else if (m_hintBaseStale) {
        setLabelText(m_stateHintLabel, QStringLiteral("【提示】编码器基准已失效，请先标定零点"));
        m_stateHintLabel->setStyleSheet(resultBlockStyle(4));
    } else if (m_hintContinuityRestored) {
        setLabelText(m_stateHintLabel,
                     QStringLiteral("【提示】已按关机前姿态恢复；若机械臂被移动过，请用『以默认姿态重标定』"));
        m_stateHintLabel->setStyleSheet(resultBlockStyle(3));
    } else {
        setLabelText(m_stateHintLabel, QString());
        m_stateHintLabel->setStyleSheet(resultBlockStyle(-1));
    }
}

void MainWindow::updateBaseStatus(const QJsonObject &base)
{
    const QJsonArray angles = base.value(QStringLiteral("angles")).toArray();
    const QJsonArray counts = base.value(QStringLiteral("counts")).toArray();
    if (angles.size() != 2 || counts.size() != 2 || !m_calibBaseLabel) return;
    const QString source = base.value(QStringLiteral("source")).toString();
    const QString setAt = base.value(QStringLiteral("set_at")).toString();
    /* b37-c01：这一行已经独占整行（卡片内宽约 350 px），不再受「只有 110 px」
     * 的宽度挤压；紧凑布局仍用短写法——它一眼能读完，也不会被省略号截掉
     * 关键数字。完整说明（来源文件、计数、时间）留在 tooltip 里。 */
    const bool compact = useCompactLayout(QSize(width(), height()));
    QString text;
    QString tooltip;
    if (source == QStringLiteral("file")) {
        text = compact
                   ? QStringLiteral("基准 %1/%2")
                         .arg(angles.at(0).toDouble(), 0, 'f', 2)
                         .arg(angles.at(1).toDouble(), 0, 'f', 2)
                   : QStringLiteral("基准 A=%1° B=%2°（文件）")
                         .arg(angles.at(0).toDouble(), 0, 'f', 2)
                         .arg(angles.at(1).toDouble(), 0, 'f', 2);
        tooltip = QStringLiteral("设基准时计数 A=%1 / B=%2；时间 %3；存于板端 calib-base.json")
                      .arg(qRound(counts.at(0).toDouble()))
                      .arg(qRound(counts.at(1).toDouble()))
                      .arg(setAt);
    } else {
        text = QStringLiteral("基准：默认标定值");
        tooltip = QStringLiteral("未设基准：使用代码内置标定值");
    }
    m_baseStatusText = text;
    /* 确认中/等应答/刚出结果时不要被 100 ms 一次的 status 刷新覆盖掉操作员
     * 正需要读的那句话。 */
    if (m_baseConfirm != NoBaseConfirm || m_calibBusy) return;
    if (m_baseResultTimer.isValid() && m_baseResultTimer.elapsed() < 8000) return;
    setCalibBaseText(m_calibBaseLabel, text);
    /* 详细 tooltip 要写在 setCalibBaseText 之后：它会把显示文本写成 tooltip，
     * 这里用「来源/计数/时间」的完整说明盖回来。 */
    m_calibBaseLabel->setToolTip(tooltip);
    setLabelStyle(m_calibBaseLabel, QStringLiteral("font-size:13px;color:#0E6B60;"));
}

void MainWindow::baseSetFinished(bool ok, const QString &text)
{
    if (!m_calibBusy) return;  // 迟到/多余的应答不改界面
    m_calibBusy = false;
    m_baseConfirm = NoBaseConfirm;
    if (m_calibAckTimer) m_calibAckTimer->stop();
    if (m_calibConfirmTimer) m_calibConfirmTimer->stop();
    clearBaseConfirm();
    m_baseResultTimer.start();
    setCalibBaseText(m_calibBaseLabel, text);
    setLabelStyle(m_calibBaseLabel, ok ? QStringLiteral("font-size:13px;color:#0E6B60;")
                                       : QStringLiteral("font-size:13px;color:#C0392B;"));
    statusBar()->showMessage(text, ok ? 8000 : 0);
    applyTaskButtons();
}

void MainWindow::resetCalibConfirm()
{
    if (m_baseConfirm == NoBaseConfirm) return;
    m_baseConfirm = NoBaseConfirm;
    clearBaseConfirm();
    setCalibBaseText(m_calibBaseLabel, m_baseStatusText.isEmpty()
                                       ? QStringLiteral("基准 —") : m_baseStatusText);
    setLabelStyle(m_calibBaseLabel, QStringLiteral("font-size:13px;color:#0E6B60;"));
}

void MainWindow::endHold()
{
    const bool wasHeld = m_heldButton != nullptr;
    const QString axis = m_heldAxis;
    m_heldButton = nullptr;
    if (m_holdTimer) m_holdTimer->stop();
    if (m_holdWatchdog) m_holdWatchdog->stop();
    if (m_holdCapTimer) m_holdCapTimer->stop();
    m_holdStartedAt = 0;
    m_heldAxis.clear();
    m_heldDirection = 0;
    m_heldLevel = 0;
    m_firstHoldId = m_lastHoldId = -1;
    if (wasHeld && m_service) {
        /* b34-c02：记下每轴「按住结束」的时刻，下一次按下做本地间隔预判。 */
        m_holdReleasedAt[axis] = QDateTime::currentMSecsSinceEpoch();
        m_service->jogRelease(axis);
    }
}

bool MainWindow::eventFilter(QObject *watched, QEvent *event)
{
    /* b29-c06：Esc 不关窗。板端全屏没有窗口管理器，误按会黑屏等看门狗。 */
    if (event->type() == QEvent::KeyPress
        && static_cast<QKeyEvent *>(event)->key() == Qt::Key_Escape)
        return true;
    if (m_heldButton &&
        ((watched == m_heldButton &&
          (event->type() == QEvent::FocusOut || event->type() == QEvent::UngrabMouse ||
           event->type() == QEvent::TouchCancel)) ||
         (watched == this && event->type() == QEvent::WindowDeactivate)))
        endHold();
    return QMainWindow::eventFilter(watched, event);
}
#endif

void MainWindow::paintEvent(QPaintEvent *event)
{
    // Single-buffered linuxfb keeps whatever was on the panel before unless the
    // window itself paints every pixel.  Filling the whole rect here guarantees
    // no stale frame can survive underneath the child widgets (that stale
    // content is what looked like flicker and "buttons hidden behind a panel").
    QPainter painter(this);
    painter.fillRect(rect(), QColor("#F7F3EA"));
    QMainWindow::paintEvent(event);
}

void MainWindow::resizeEvent(QResizeEvent *event)
{
    QMainWindow::resizeEvent(event);
    /* v3 P1（b38-c04）：版式用伸缩比 + 画布内浮层，尺寸变化只需重排浮层几何。 */
#ifdef CAN_SERVICE_BACKEND
    layoutPoseOverlays();
#endif
}
#ifdef CAN_SERVICE_BACKEND
/* ================== v3 P1（b38-c04）：画布内浮层几何 ==================
 * 读数框（末端 / A 角度+故障 / B 角度+故障）、两颗「详情」键与提示条都是
 * poseView 的子控件——版式图里它们本来就压在画布上，而且只有这样做画布才能
 * 整块吃到 ≥562×450。父控件是 poseView，几何只能手算，每次尺寸变化后重排。 */
void MainWindow::layoutPoseOverlays()
{
    if (!m_poseView || !m_tipBox || !m_axisBoxA || !m_axisBoxB
        || !m_stateHintLabel || !m_aDetailToggle || !m_bDetailToggle
        || !m_aDetailPanel || !m_bDetailPanel)
        return;
    const int W = m_poseView->width();
    const int H = m_poseView->height();
    if (W < 120 || H < 200) return;
    const int margin = 8;
    const int gap = 8;
    /* 三行：轴别(12px) + 角度(17px) + 故障(12px)。17px 字实测行盒约 25 px，
     * 加上下内边距 6 与两行小字 36，68 才不压缩角度行（66 只给到 24 → 断言报裁切）。 */
    /* 胶囊高 52：12px 轴别行(18) + 17px 角度行(25) + 上下内边距(6) = 49，留 3 px 余量。
     * 定稿图的三块读数是贴边小胶囊，比原来 68 px 的等高方框省下 16 px 给臂形。 */
    const int boxHeight = 52;
    const int inner = W - 2 * margin;
    /* 三只读数框横向铺满：末端约 27%，剩下一半给 A、一半给 B。 */
    const int tipWidth = qBound(120, inner * 27 / 100, 210);
    const int axisWidth = qMax(120, (inner - tipWidth - 2 * gap) / 2);
    m_tipBox->setGeometry(margin, margin, tipWidth, boxHeight);
    m_axisBoxA->setGeometry(margin + tipWidth + gap, margin, axisWidth, boxHeight);
    m_axisBoxB->setGeometry(margin + tipWidth + 2 * gap + axisWidth, margin,
                            inner - tipWidth - 2 * gap - axisWidth, boxHeight);

    /* 提示条贴画布底边，高度按折行后的实际需要取（上限 64，两句中文也够）。 */
    const int hintHeight = qBound(34, m_stateHintLabel->heightForWidth(inner), 64);
    const int hintTop = H - margin - hintHeight;
    m_stateHintLabel->setGeometry(margin, hintTop, inner, hintHeight);

    /* 两颗「详情」键排在提示条右上方，64×48（高于 §四 的 48×48 下限）。 */
    const int toggleWidth = 64;
    const int toggleHeight = 48;
    const int toggleTop = hintTop - gap - toggleHeight;
    m_bDetailToggle->setGeometry(W - margin - toggleWidth, toggleTop, toggleWidth, toggleHeight);
    m_aDetailToggle->setGeometry(W - margin - 2 * toggleWidth - gap, toggleTop,
                                 toggleWidth, toggleHeight);

    /* 展开的两段诊断并排放在画布中部，避开顶部读数框、底部提示条与折叠键。 */
    const int panelTop = margin + boxHeight + gap;
    const int panelBottom = toggleTop - gap;
    const int panelHeight = qBound(88, panelBottom - panelTop, 140);
    const int panelWidth = qMax(150, (inner - gap) / 2);
    m_aDetailPanel->setGeometry(margin, panelTop, panelWidth, panelHeight);
    m_bDetailPanel->setGeometry(margin + panelWidth + gap, panelTop,
                                inner - panelWidth - gap, panelHeight);
}

/* ================== v3 P1（b38-c04）：几何断言 ==================
 * 一份断言，两个入口共用：启动时 JOINT_UI_GEOMETRY=1 的 700 ms 钩子（抓原文），
 * 以及 tests/can-service/test_ui_p1.cpp 的 layoutAudit 用例。每条失败都打印
 * 「期望 / 实测」；返回 false 表示至少一条不达标。断言名一律 GEOM_*。 */
bool MainWindow::runGeometryAudit()
{
    layoutPoseOverlays();
    if (QWidget *central = centralWidget()) {
        if (QLayout *layout = central->layout()) layout->activate();
    }
    QCoreApplication::processEvents();
    layoutPoseOverlays();

    bool ok = true;
    int failures = 0;
    auto rectOf = [this](QWidget *widget) {
        return widget ? QRect(widget->mapTo(this, QPoint(0, 0)), widget->size()) : QRect();
    };
    auto report = [&ok, &failures](bool passed, const QString &name, const QString &detail) {
        qInfo().noquote() << name << (passed ? "PASS" : "FAIL") << detail;
        if (!passed) { ok = false; ++failures; }
    };
    qInfo().noquote() << "GEOM_SCREEN" << QGuiApplication::primaryScreen()->geometry()
                      << "GEOM_WINDOW" << width() << "x" << height();

    auto isAncestor = [](QWidget *ancestor, QWidget *child) {
        for (QWidget *p = child->parentWidget(); p; p = p->parentWidget())
            if (p == ancestor) return true;
        return false;
    };
    auto isOverlay = [this](QWidget *widget) {
        for (QWidget *p = widget; p; p = p->parentWidget())
            if (p == m_poseView) return true;
        return false;
    };
    auto inStatusBar = [this, isAncestor](QWidget *widget) {
        QStatusBar *bar = statusBar();
        return bar && (widget == bar || isAncestor(bar, widget));
    };

    /* ---------- 1. 三卡：在窗口内、屏边 ≥10、左右顺序、等高等位、互不重叠 ---------- */
    QWidget *controlCard = findChild<QWidget *>(QStringLiteral("controlCard"));
    QWidget *posePanel = findChild<QWidget *>(QStringLiteral("posePanel"));
    QWidget *taskCard = findChild<QWidget *>(QStringLiteral("taskCard"));
    const QRect controlRect = rectOf(controlCard);
    const QRect poseRect = rectOf(posePanel);
    const QRect taskRect = rectOf(taskCard);
    for (const auto &pair : {qMakePair(QStringLiteral("controlCard"), controlRect),
                             qMakePair(QStringLiteral("posePanel"), poseRect),
                             qMakePair(QStringLiteral("taskCard"), taskRect)})
        qInfo().noquote() << "GEOM_CARD" << pair.first
                          << "x=" << pair.second.x() << "y=" << pair.second.y()
                          << "w=" << pair.second.width() << "h=" << pair.second.height();
    const int margin = 10;
    bool cardsOk = controlCard && posePanel && taskCard;
    for (const QRect &r : {controlRect, poseRect, taskRect}) {
        if (r.isEmpty() || r.x() < margin || r.y() < margin
            || r.right() > width() - margin || r.bottom() > height() - margin)
            cardsOk = false;
    }
    if (!controlRect.isEmpty() && !poseRect.isEmpty() && controlRect.right() + 8 > poseRect.left()) cardsOk = false;
    if (!poseRect.isEmpty() && !taskRect.isEmpty() && poseRect.right() + 8 > taskRect.left()) cardsOk = false;
    if (!controlRect.isEmpty() && !taskRect.isEmpty() && controlRect.intersects(taskRect)) cardsOk = false;
    if (!poseRect.isEmpty() && (poseRect.intersects(controlRect) || poseRect.intersects(taskRect))) cardsOk = false;
    if (controlRect.top() != poseRect.top() || poseRect.top() != taskRect.top()) cardsOk = false;
    if (controlRect.height() != poseRect.height() || poseRect.height() != taskRect.height()) cardsOk = false;
    report(cardsOk, QStringLiteral("GEOM_CARDS"),
           QStringLiteral("期望 三卡等高同位、屏边≥%1 px、卡间净距≥8；实测 卡间距=%2/%3 高=%4/%5/%6")
               .arg(margin)
               .arg(poseRect.left() - controlRect.right() - 1)
               .arg(taskRect.left() - poseRect.right() - 1)
               .arg(controlRect.height()).arg(poseRect.height()).arg(taskRect.height()));

    /* ---------- DBG（临时，交付前删除）---------- */
    for (const QString &cardName : {QStringLiteral("controlCard"), QStringLiteral("taskCard")}) {
        if (QWidget *card = findChild<QWidget *>(cardName)) {
            qInfo().noquote() << "DBG_CARD" << card->objectName() << "min"
                              << card->minimumSizeHint() << "hint" << card->sizeHint();
            if (QLayout *layout = card->layout()) {
                for (int i = 0; i < layout->count(); ++i) {
                    QLayoutItem *item = layout->itemAt(i);
                    QWidget *child = item->widget();
                    qInfo().noquote() << "   DBG_ROW" << i
                                      << (child ? child->objectName() : QStringLiteral("<layout>"))
                                      << "min" << (child ? child->minimumSizeHint() : item->minimumSize())
                                      << "hint" << (child ? child->sizeHint() : item->sizeHint());
                }
            }
        }
    }

    /* ---------- 2. 姿态画布 ≥562×450 且在中间卡内 ---------- */
    const QRect canvasRect = rectOf(m_poseView);
    qInfo().noquote() << "GEOM_CANVAS poseView"
                      << "x=" << canvasRect.x() << "y=" << canvasRect.y()
                      << "w=" << canvasRect.width() << "h=" << canvasRect.height();
    const bool canvasOk = m_poseView && m_poseView->isVisible()
                          && canvasRect.width() >= 562 && canvasRect.height() >= 450
                          && poseRect.contains(canvasRect);
    report(canvasOk, QStringLiteral("GEOM_CANVAS_SIZE"),
           QStringLiteral("期望 ≥562×450 且在 posePanel 内；实测 %1×%2 inside=%3")
               .arg(canvasRect.width()).arg(canvasRect.height())
               .arg(poseRect.contains(canvasRect) ? 1 : 0));

    /* ---------- 3. 急停 ≥96×64 ---------- */
    const QRect emergencyRect = rectOf(m_emergencyButton);
    const bool emergencyOk = m_emergencyButton && m_emergencyButton->isVisible()
                             && emergencyRect.width() >= 96 && emergencyRect.height() >= 64;
    report(emergencyOk, QStringLiteral("GEOM_EMERGENCY"),
           QStringLiteral("期望 ≥96×64 且可见；实测 %1×%2 visible=%3")
               .arg(emergencyRect.width()).arg(emergencyRect.height())
               .arg(m_emergencyButton && m_emergencyButton->isVisible() ? 1 : 0));

    /* ---------- 4. 所有可点控件 ≥48×48；相邻可点净距 ≥8；不重叠；屏边 ≥10 ---------- */
    QList<QWidget *> clickables;
    QList<QWidget *> flowLabels;
    for (QWidget *widget : findChildren<QWidget *>()) {
        if (!widget->isVisible() || inStatusBar(widget) || isOverlay(widget)) continue;
        if (qobject_cast<QAbstractButton *>(widget) || qobject_cast<QComboBox *>(widget)
            || qobject_cast<QDoubleSpinBox *>(widget))
            clickables.append(widget);
        else if (qobject_cast<QLabel *>(widget) && !widget->objectName().isEmpty())
            flowLabels.append(widget);
    }
    bool targetsOk = true;
    for (QWidget *widget : clickables) {
        const QRect r = rectOf(widget);
        if (r.width() < 48 || r.height() < 48) {
            targetsOk = false;
            qInfo().noquote() << "GEOM_TARGET_SMALL" << widget->objectName()
                              << "期望 ≥48×48 实测" << r.width() << "x" << r.height();
        }
    }
    report(targetsOk, QStringLiteral("GEOM_TARGET_MIN"),
           QStringLiteral("可点控件 %1 个，期望全部 ≥48×48").arg(clickables.size()));

    bool gapOk = true;
    int minObservedGap = 1 << 20;
    QString gapDetail;
    for (int i = 0; i < clickables.size(); ++i) {
        for (int j = i + 1; j < clickables.size(); ++j) {
            if (isAncestor(clickables.at(i), clickables.at(j))
                || isAncestor(clickables.at(j), clickables.at(i)))
                continue;
            const QRect a = rectOf(clickables.at(i));
            const QRect b = rectOf(clickables.at(j));
            const bool rowsOverlap = a.top() <= b.bottom() && b.top() <= a.bottom();
            const bool colsOverlap = a.left() <= b.right() && b.left() <= a.right();
            int gap = -1;
            if (rowsOverlap) gap = qMax(gap, qMax(b.left() - a.right() - 1, a.left() - b.right() - 1));
            if (colsOverlap) gap = qMax(gap, qMax(b.top() - a.bottom() - 1, a.top() - b.bottom() - 1));
            if (gap < 0 || gap > 24) continue;   // 只约束「相邻」的一对
            minObservedGap = qMin(minObservedGap, gap);
            if (gap < 8) {
                gapOk = false;
                gapDetail = QStringLiteral("%1 ↔ %2 之间 %3 px")
                                .arg(clickables.at(i)->objectName(),
                                     clickables.at(j)->objectName()).arg(gap);
            }
        }
    }
    report(gapOk, QStringLiteral("GEOM_TARGET_GAP"),
           QStringLiteral("期望 相邻可点净距 ≥8 px；实测最小 %1 px %2")
               .arg(minObservedGap == (1 << 20) ? -1 : minObservedGap).arg(gapDetail));

    bool overlapOk = true;
    for (int i = 0; i < clickables.size(); ++i) {
        for (int j = i + 1; j < clickables.size(); ++j) {
            if (isAncestor(clickables.at(i), clickables.at(j))
                || isAncestor(clickables.at(j), clickables.at(i)))
                continue;
            if (rectOf(clickables.at(i)).intersects(rectOf(clickables.at(j)))) {
                overlapOk = false;
                qInfo().noquote() << "GEOM_OVERLAP_PAIR" << clickables.at(i)->objectName()
                                  << clickables.at(j)->objectName();
            }
        }
    }
    report(overlapOk, QStringLiteral("GEOM_OVERLAP"),
           QStringLiteral("可点控件两两不重叠；重叠对数=%1").arg(overlapOk ? 0 : 1));

    bool screenOk = true;
    for (QWidget *widget : clickables + flowLabels) {
        const QRect r = rectOf(widget);
        if (r.x() < margin || r.y() < margin
            || r.right() > width() - margin || r.bottom() > height() - margin) {
            screenOk = false;
            qInfo().noquote() << "GEOM_SCREEN_MARGIN" << widget->objectName()
                              << "rect=" << r << "期望 屏边 ≥" << margin;
        }
    }
    report(screenOk, QStringLiteral("GEOM_SCREEN_EDGE"),
           QStringLiteral("期望 每个可见控件距窗口边缘 ≥%1 px").arg(margin));

    /* ---------- 5. 字号五级 ---------- */
    bool levelOk[6] = {false, true, true, true, true, true};
    for (int i = 0; i < kFontLevelCount; ++i) {
        const FontLevelSpec &spec = kFontLevels[i];
        const QList<QWidget *> targets = findChildren<QWidget *>(QString::fromLatin1(spec.name));
        for (QWidget *widget : targets) {
            if (!widget->isVisible()) continue;
            int px = widget->font().pixelSize();
            if (px < 0) px = qRound(widget->font().pointSizeF() * widget->logicalDpiY() / 72.0);
            /* v3 §七：演示模式（S16_DEMO_MODE=1）把 A/B 角度抬到 24 px，这是
             * 该模式的既定行为，不算破坏五级字号表；其它控件仍按表卡。 */
            const bool demoAngle = m_demoMode && spec.level == 4
                                   && (QString::fromLatin1(spec.name)
                                           == QStringLiteral("canAxisAAngle")
                                       || QString::fromLatin1(spec.name)
                                              == QStringLiteral("canAxisBAngle"));
            const bool passed = demoAngle ? px == 24 : px == spec.px;
            if (!passed) levelOk[spec.level] = false;
            qInfo().noquote() << "GEOM_FONT_ITEM" << spec.name
                              << "L" + QString::number(spec.level)
                              << "期望" << spec.px << "实测" << px
                              << (passed ? "PASS" : "FAIL");
        }
    }
    const QStringList levelNames = {QStringLiteral("L1"), QStringLiteral("L2"),
                                    QStringLiteral("L3"), QStringLiteral("L4"),
                                    QStringLiteral("L5")};
    for (int level = 1; level <= 5; ++level)
        report(levelOk[level], QStringLiteral("GEOM_FONT_") + levelNames.value(level - 1),
               QStringLiteral("该级控件实测字号与 kFontLevels 一致"));

    /* ---------- 6. 画布浮层：都在画布内、两两净距 ≥8、不压提示条 ---------- */
    QList<QWidget *> overlayWidgets;
    overlayWidgets << m_tipBox << m_axisBoxA << m_axisBoxB << m_stateHintLabel
                   << static_cast<QWidget *>(m_aDetailToggle)
                   << static_cast<QWidget *>(m_bDetailToggle);
    bool overlayOk = true;
    for (QWidget *widget : overlayWidgets) {
        if (!widget || !widget->isVisible()) { overlayOk = false; continue; }
        if (!canvasRect.contains(rectOf(widget))) {
            overlayOk = false;
            qInfo().noquote() << "GEOM_OVERLAY_OUTSIDE" << widget->objectName()
                              << rectOf(widget) << "canvas=" << canvasRect;
        }
    }
    for (int i = 0; i < overlayWidgets.size(); ++i) {
        for (int j = i + 1; j < overlayWidgets.size(); ++j) {
            QWidget *a = overlayWidgets.at(i);
            QWidget *b = overlayWidgets.at(j);
            if (!a || !b || !a->isVisible() || !b->isVisible()) continue;
            if (isAncestor(a, b) || isAncestor(b, a)) continue;
            if (rectOf(a).intersects(rectOf(b))) {
                overlayOk = false;
                qInfo().noquote() << "GEOM_OVERLAY_OVERLAP" << a->objectName()
                                  << b->objectName();
            }
        }
    }
    report(overlayOk, QStringLiteral("GEOM_OVERLAY"),
           QStringLiteral("期望 读数框/折叠键/提示条都在画布内且互不叠压"));

    /* ---------- 7. 详情：默认收起，展开两段都不越界、不叠压 ---------- */
    const bool collapsedOk = m_aDetailPanel && m_bDetailPanel
                             && !m_aDetailPanel->isVisible() && !m_bDetailPanel->isVisible();
    report(collapsedOk, QStringLiteral("GEOM_DETAIL_COLLAPSED"),
           QStringLiteral("期望 aDetailPanel/bDetailPanel 默认不可见"));
    const bool expandedReachable = m_aDetailToggle->isVisible() && m_bDetailToggle->isVisible();
    bool expandedOk = expandedReachable;
    if (expandedReachable) {
        m_aDetailToggle->click();
        m_bDetailToggle->click();
        QCoreApplication::processEvents();
        layoutPoseOverlays();
        QCoreApplication::processEvents();
        for (QWidget *panel : {m_aDetailPanel, m_bDetailPanel}) {
            if (!panel->isVisible() || !canvasRect.contains(rectOf(panel))) {
                expandedOk = false;
                qInfo().noquote() << "GEOM_DETAIL_EXPANDED_BAD" << panel->objectName()
                                  << rectOf(panel) << "canvas=" << canvasRect;
            }
        }
        const QRect aRect = rectOf(m_aDetailPanel);
        const QRect bRect = rectOf(m_bDetailPanel);
        if (aRect.intersects(bRect)) expandedOk = false;
        QList<QWidget *> avoid;
        avoid << m_tipBox << m_axisBoxA << m_axisBoxB << m_stateHintLabel
              << static_cast<QWidget *>(m_aDetailToggle)
              << static_cast<QWidget *>(m_bDetailToggle);
        for (QWidget *widget : avoid) {
            if (!widget) continue;
            if (aRect.intersects(rectOf(widget)) || bRect.intersects(rectOf(widget)))
                expandedOk = false;
        }
        m_aDetailToggle->click();
        m_bDetailToggle->click();
        QCoreApplication::processEvents();
        layoutPoseOverlays();
        QCoreApplication::processEvents();
    }
    report(expandedOk, QStringLiteral("GEOM_DETAIL_EXPANDED"),
           QStringLiteral("期望 展开后两段诊断都在画布内、与读数框/提示条/折叠键不叠压"));

    /* ---------- 8. 文字不被裁（含浮层文字） ---------- */
    bool textFitOk = true;
    int textFitChecked = 0;
    for (QWidget *widget : flowLabels + QList<QWidget *>{m_tipLabel, m_axisAngleA, m_axisAngleB}) {
        QLabel *label = qobject_cast<QLabel *>(widget);
        if (!label || !label->isVisible()) continue;
        const QString text = label->text();
        if (text.isEmpty()) continue;
        const QRect r = rectOf(label);
        const QFontMetrics metrics(label->font());
        bool fits = true;
        QString kind = QStringLiteral("nowrap");
        int measured = 0;
        if (label->property("b37Elide").toBool()) {
            kind = QStringLiteral("elide");
            measured = metrics.horizontalAdvance(text);
            fits = measured <= r.width();
        } else if (label->wordWrap()) {
            kind = QStringLiteral("wrap");
            measured = metrics.boundingRect(QRect(0, 0, r.width(), 0),
                                             Qt::TextWordWrap, text).height();
            fits = measured <= r.height() && label->heightForWidth(r.width()) <= r.height();
        } else {
            /* 用渲染同一套字体量，不做放大系数：离屏字体与板端思源黑体的
             * 宽度差由 P4 实屏复核（方案 §七 已列该风险），断言不假装覆盖它。 */
            measured = metrics.horizontalAdvance(text);
            fits = measured <= r.width() && metrics.boundingRect(text).height() <= r.height();
        }
        ++textFitChecked;
        if (!fits) {
            textFitOk = false;
            qInfo().noquote() << "GEOM_TEXT_FIT_OVERFLOW" << label->objectName()
                              << kind << "实测" << measured
                              << "rect=" << r.width() << "x" << r.height();
        }
    }
    report(textFitOk, QStringLiteral("GEOM_TEXT_FIT"),
           QStringLiteral("检查 %1 条可见文本，期望外框不超过控件").arg(textFitChecked));

    /* ---------- 9. 顶栏五项：都在、互不重叠、模式键 ≥96×44 ---------- */
    QList<QWidget *> topItems;
    QStringList topNames;
    topItems << findChild<QWidget *>(QStringLiteral("pageTitle"))
             << findChild<QWidget *>(QStringLiteral("sleepBadge"))
             << findChild<QWidget *>(QStringLiteral("sleepButton"));
    topNames << QStringLiteral("pageTitle") << QStringLiteral("sleepBadge")
             << QStringLiteral("sleepButton");
    QPushButton *simModeButton = nullptr;
    QPushButton *actualModeButton = nullptr;
    for (QPushButton *button : findChildren<QPushButton *>(QStringLiteral("modeButton"))) {
        if (button->text().contains(QStringLiteral("模拟"))) simModeButton = button;
        else if (button->text().contains(QStringLiteral("实际"))) actualModeButton = button;
    }
    topItems << simModeButton << actualModeButton;
    topNames << QStringLiteral("simModeButton") << QStringLiteral("actualModeButton");
    bool topOk = true;
    int topCount = 0;
    for (int i = 0; i < topItems.size(); ++i) {
        QWidget *widget = topItems.at(i);
        if (!widget || !widget->isVisible()) { topOk = false; continue; }
        ++topCount;
        const QRect r = rectOf(widget);
        qInfo().noquote() << "GEOM_TOPBAR_ITEM" << topNames.at(i) << r;
        for (int j = i + 1; j < topItems.size(); ++j) {
            QWidget *other = topItems.at(j);
            if (!other) continue;
            if (r.intersects(rectOf(other))) {
                topOk = false;
                qInfo().noquote() << "GEOM_TOPBAR_OVERLAP" << topNames.at(i)
                                  << topNames.at(j);
            }
        }
        if (r.x() < margin || r.right() > width() - margin) topOk = false;
    }
    for (QPushButton *button : {simModeButton, actualModeButton})
        if (!button || rectOf(button).width() < 96 || rectOf(button).height() < 44) topOk = false;
    if (topCount != 5) topOk = false;
    report(topOk, QStringLiteral("GEOM_TOPBAR"),
           QStringLiteral("期望 5 项齐全、互不重叠、模式键 ≥96×44；实测项数=%1").arg(topCount));

    /* ---------- 10. 状态行 / 隐藏项 / 默认档位 ---------- */
    const bool statusRowsOk = m_statuswordValue && !m_statuswordValue->isVisible()
                              && m_modeValue && m_modeValue->isVisible()
                              && m_connectionValue && m_connectionValue->isVisible()
                              && m_stateValue && m_stateValue->isVisible();
    report(statusRowsOk, QStringLiteral("GEOM_STATUS_ROWS"),
           QStringLiteral("期望 服务/驱动/控制模式 三行可见、状态字行隐藏"));
    const bool exitHidden = m_exitButton && !m_exitButton->isVisible();
    report(exitHidden, QStringLiteral("GEOM_EXIT_HIDDEN"),
           QStringLiteral("板端不显示「退出」键"));
    const bool metricsHidden = m_positionValue && !m_positionValue->isVisible();
    report(metricsHidden, QStringLiteral("GEOM_METRICS_HIDDEN"),
           QStringLiteral("CAN 构建不显示 EtherCAT 三指标行"));
    QRadioButton *level25 = findChild<QRadioButton *>(QStringLiteral("speedLevel25"));
    report(level25 && level25->isChecked(), QStringLiteral("GEOM_LEVEL_DEFAULT_25"),
           QStringLiteral("默认速度档为快速（B 轴 25%）"));

    /* ---------- 11. 演示模式与常显态的差别 ---------- */
    if (m_demoMode) {
        const bool demoOk = m_aDetailToggle->isVisible() && m_bDetailToggle->isVisible()
                            && !m_axisFaultA->isVisible() && !m_axisFaultB->isVisible()
                            && m_axisAngleA->font().pixelSize() == 24
                            && m_axisAngleB->font().pixelSize() == 24;
        report(demoOk, QStringLiteral("GEOM_DEMO_MODE"),
               QStringLiteral("期望 诊断行隐藏、角度 24px、两颗「详情」入口仍在；实测 角度=%1/%2 入口=%3/%4")
                   .arg(m_axisAngleA->font().pixelSize()).arg(m_axisAngleB->font().pixelSize())
                   .arg(m_aDetailToggle->isVisible() ? 1 : 0)
                   .arg(m_bDetailToggle->isVisible() ? 1 : 0));
    } else {
        const bool normalOk = m_axisFaultA->isVisible() && m_axisFaultB->isVisible()
                              && m_axisAngleA->font().pixelSize() == 17;
        report(normalOk, QStringLiteral("GEOM_DEMO_MODE"),
               QStringLiteral("常显态：故障行可见、角度 17px（实测 %1）")
                   .arg(m_axisAngleA->font().pixelSize()));
    }

    /* ================= v3 P2（b38-c05）：视觉打磨断言组 =================
     * 独立成组：胶囊读数版式、下拉全文案、执行键尺寸、spin 内边距、状态栏三项、
     * 画布有效高度。每条失败都打印「期望 / 实测」，组内任一失败即整体 FAIL。 */
    {
        /* --- 12. 读数胶囊：三块贴边、高 52、互不叠压、读数 17 px --- */
        const QRect tipRect = QRect(m_tipBox->mapTo(m_poseView, QPoint(0, 0)), m_tipBox->size());
        const QRect boxARect = QRect(m_axisBoxA->mapTo(m_poseView, QPoint(0, 0)), m_axisBoxA->size());
        const QRect boxBRect = QRect(m_axisBoxB->mapTo(m_poseView, QPoint(0, 0)), m_axisBoxB->size());
        const bool capsuleHeights = tipRect.height() == 52 && boxARect.height() == 52
                                    && boxBRect.height() == 52;
        const bool capsuleTop = tipRect.top() == 8 && boxARect.top() == 8 && boxBRect.top() == 8;
        const bool capsuleNoOverlap = !tipRect.intersects(boxARect) && !boxARect.intersects(boxBRect)
                                      && boxBRect.right() <= m_poseView->width() - 8;
        report(capsuleHeights && capsuleTop && capsuleNoOverlap,
               QStringLiteral("GEOM_P2_CAPSULE"),
               QStringLiteral("期望 三个胶囊高 52、顶边 8、互不叠压且贴右边界；实测 高=%1/%2/%3 顶=%4/%5/%6 右缘=%7/(画布宽-8=%8)")
                   .arg(tipRect.height()).arg(boxARect.height()).arg(boxBRect.height())
                   .arg(tipRect.top()).arg(boxARect.top()).arg(boxBRect.top())
                   .arg(boxBRect.right()).arg(m_poseView->width() - 8));
        const bool readoutFont = m_tipLabel->font().pixelSize() == 17
                                 && m_axisAngleA->font().pixelSize() == 17
                                 && m_axisAngleB->font().pixelSize() == 17;
        report(readoutFont, QStringLiteral("GEOM_P2_READOUT_FONT_L4"),
               QStringLiteral("期望 三处读数均 17px（L4）；实测 %1/%2/%3")
                   .arg(m_tipLabel->font().pixelSize()).arg(m_axisAngleA->font().pixelSize())
                   .arg(m_axisAngleB->font().pixelSize()));

        /* --- 13. 示例轨迹下拉：两项文案完整可读（不靠省略号） --- */
        QComboBox *combo = findChild<QComboBox *>(QStringLiteral("shapeCombo"));
        bool comboOk = combo && combo->count() == 2;
        QString comboDetail;
        if (combo) {
            /* 可用文字宽 = 控件宽 - 内边距(2×8) - 下拉箭头(26)。Qt 只在放不下时
             * 才省略，所以「文字实测宽 ≤ 可用宽」就等于「完整显示」。 */
            const QFontMetrics fm(combo->font());
            const int usable = combo->width() - 16 - 26;
            for (int i = 0; i < combo->count(); ++i) {
                const int need = fm.horizontalAdvance(combo->itemText(i));
                if (need > usable) comboOk = false;
                comboDetail += QStringLiteral(" [%1] 需 %2 / 可用 %3")
                                   .arg(combo->itemText(i)).arg(need).arg(usable);
            }
        }
        report(comboOk, QStringLiteral("GEOM_P2_COMBO_TEXT"),
               QStringLiteral("期望 两项文案宽度 ≤ 可用宽（不省略）；实测%1").arg(comboDetail));

        QPushButton *shapeExec = findChild<QPushButton *>(QStringLiteral("shapeExecuteButton"));
        report(shapeExec && shapeExec->width() >= 48 && shapeExec->height() >= 48,
               QStringLiteral("GEOM_P2_EXEC_TOUCH"),
               QStringLiteral("期望 执行键 ≥48×48；实测 %1×%2")
                   .arg(shapeExec ? shapeExec->width() : 0).arg(shapeExec ? shapeExec->height() : 0));

        /* --- 14. 角度输入框右端不贴卡边（≥10 px） --- */
        const QRect spinBRect = rectOf(m_angleBSpin);
        const int spinInset = taskRect.right() - spinBRect.right();
        report(spinInset >= 10, QStringLiteral("GEOM_P2_SPIN_INSET"),
               QStringLiteral("期望 右侧内边距 ≥10；实测 %1（spin 右缘 %2 / 卡右缘 %3）")
                   .arg(spinInset).arg(spinBRect.right()).arg(taskRect.right()));

        /* --- 15. 状态栏三项常驻读数在、可见、缺数据时是「—」而不是空白 --- */
        const bool fieldsPresent = m_statusCountsLabel && m_statusFeedbackLabel
                                   && m_statusFirmwareLabel
                                   && m_statusCountsLabel->isVisible()
                                   && m_statusFeedbackLabel->isVisible()
                                   && m_statusFirmwareLabel->isVisible();
        const bool fieldsPlaceholder = !m_statusCountsLabel->text().isEmpty()
                                       && !m_statusFeedbackLabel->text().isEmpty()
                                       && !m_statusFirmwareLabel->text().isEmpty();
        report(fieldsPresent && fieldsPlaceholder, QStringLiteral("GEOM_P2_STATUS_FIELDS"),
               QStringLiteral("期望 计数/回传/固件三项常驻可见且有占位；实测 可见=%1/%2/%3 文案=「%4」「%5」「%6」")
                   .arg(m_statusCountsLabel && m_statusCountsLabel->isVisible() ? 1 : 0)
                   .arg(m_statusFeedbackLabel && m_statusFeedbackLabel->isVisible() ? 1 : 0)
                   .arg(m_statusFirmwareLabel && m_statusFirmwareLabel->isVisible() ? 1 : 0)
                   .arg(m_statusCountsLabel ? m_statusCountsLabel->text() : QStringLiteral("-"))
                   .arg(m_statusFeedbackLabel ? m_statusFeedbackLabel->text() : QStringLiteral("-"))
                   .arg(m_statusFirmwareLabel ? m_statusFirmwareLabel->text() : QStringLiteral("-")));

        /* --- 16. 画布有效高度：胶囊占掉顶部后仍 ≥450，且底部浮层不越界 --- */
        const int canvasHeight = m_poseView->height();
        const int hintInset = m_poseView->height() - (m_stateHintLabel->mapTo(m_poseView, QPoint(0, 0)).y()
                                                      + m_stateHintLabel->height());
        const bool canvasOk = canvasHeight >= 450 && hintInset == 8 && capsuleTop;
        report(canvasOk, QStringLiteral("GEOM_P2_CANVAS"),
               QStringLiteral("期望 画布高 ≥450 且提示条距底边 8；实测 高=%1 底距=%2")
                   .arg(canvasHeight).arg(hintInset));

        /* --- 17. 字体五级实测表（FONT-SCALE.md 的数据源） --- */
        struct LevelSample { int level; const char *objectName; };
        const LevelSample samples[] = {
            {1, "pageTitle"},
            {2, "sectionTitle"},
            {2, "axisCardTitle"},
            {3, "emergencyButton"},
            {3, "moveAngleButton"},
            {3, "shapeCombo"},
            {4, "tipReadoutLabel"},
            {4, "canAxisAAngle"},
            {4, "angleASpin"},
            {5, "systemKey"},
            {5, "shapeResultLabel"},
            {5, "connectionValue"},
            {5, "sleepBadge"},
        };
        for (const LevelSample &sample : samples) {
            QWidget *widget = findChild<QWidget *>(QString::fromLatin1(sample.objectName));
            if (!widget) continue;
            const QFont font = widget->font();
            const QFontMetrics metrics(font);
            QString text;
            if (QLabel *label = dynamic_cast<QLabel *>(widget)) text = label->text();
            else if (QAbstractButton *button = dynamic_cast<QAbstractButton *>(widget))
                text = button->text();
            else if (QComboBox *box = dynamic_cast<QComboBox *>(widget)) text = box->currentText();
            else if (QAbstractSpinBox *spin = dynamic_cast<QAbstractSpinBox *>(widget))
                text = spin->text();
            const QRect box = metrics.boundingRect(text);
            const QRect widgetRect = rectOf(widget);
            const bool fits = box.height() <= widgetRect.height() && box.width() <= widgetRect.width();
            qInfo().noquote() << "GEOM_P2_FONT_SAMPLE L" + QString::number(sample.level)
                              << sample.objectName << "px=" << font.pixelSize()
                              << "text=" << text
                              << "metrics=" << box.width() << "x" << box.height()
                              << "rect=" << widgetRect.width() << "x" << widgetRect.height()
                              << (fits ? "FITS" : "OVERFLOW");
            if (!fits) report(false, QStringLiteral("GEOM_P2_FONT_L%1").arg(sample.level),
                              QStringLiteral("期望 文字外框 ≤ 控件矩形；实测 %1×%2 / 矩形 %3×%4")
                                  .arg(box.width()).arg(box.height())
                                  .arg(widgetRect.width()).arg(widgetRect.height()));
        }

        /* --- 18. 逐控件矩形测量 CSV（CONTROL-MEASURE.csv 的数据源） --- */
        const QString csvPath = qEnvironmentVariable("S16_UI_MEASURE_CSV");
        if (!csvPath.isEmpty()) {
            QFile file(csvPath);
            if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
                QTextStream out(&file);
                out.setCodec("UTF-8");
                out << "objectName,x,y,w,h,font_px,min_touch_ok\n";
                for (QWidget *widget : findChildren<QWidget *>()) {
                    if (widget == this || isOverlay(widget) || inStatusBar(widget)) continue;
                    if (!widget->isVisible() || widget->objectName().isEmpty()) continue;
                    if (!qobject_cast<QAbstractButton *>(widget)
                        && !qobject_cast<QComboBox *>(widget)
                        && !qobject_cast<QAbstractSpinBox *>(widget))
                        continue;
                    const QRect r = rectOf(widget);
                    const int needW = widget->objectName() == QLatin1String("emergencyButton") ? 96 : 48;
                    const int needH = widget->objectName() == QLatin1String("emergencyButton") ? 64 : 48;
                    out << widget->objectName() << "," << r.x() << "," << r.y() << ","
                        << r.width() << "," << r.height() << ","
                        << widget->font().pixelSize() << ","
                        << (r.width() >= needW && r.height() >= needH ? "PASS" : "FAIL") << "\n";
                }
                file.close();
                qInfo().noquote() << "GEOM_P2_MEASURE_CSV" << csvPath;
            }
        }
    }

    const bool result = ok;
    qInfo().noquote() << "GEOM_ASSERT" << (result ? "PASS" : "FAIL")
                      << "FAILURES" << failures
                      << "WINDOW" << width() << "x" << height();
    return result;
}
#endif