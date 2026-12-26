#ifndef POSEVIEW_H
#define POSEVIEW_H

#include <QJsonObject>
#include <QList>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <QWidget>

/* 实时姿态可视化：用服务 status.pose 的 link_deg（两上臂链接角）与 tip_cm
 * 画五连杆（基座间距 8 cm、上臂 4 cm、前臂 7 cm）。几何与 can-linux 的五连杆
 * 模型一致，但这里只做显示，不换算 counts、不下发任何请求。
 * 无回读时画灰色「—」占位：不崩、不猜。
 *
 * b40-c01（C-131）：不可解（tip_cm=null/reachable=false）时臂形整块消失是缺陷。
 * 现在只要拿到 link_deg 就画两段上臂（基座→肘，纯角度可算，不依赖正解），
 * 末端可解时才补前臂与末端点；不可解在画布内提示「末端不可解：两轴角度差过大」。 */
class PoseView : public QWidget
{
    Q_OBJECT
public:
    explicit PoseView(QWidget *parent = nullptr);

    /* pose 对象来自 status：{link_deg:[a,b], tip_cm:[x,y]|null, reachable:bool}。
     * 空对象表示无回读，界面回到占位。 */
    void setPoseObject(const QJsonObject &pose);
    void clearPose();

    bool hasPose() const { return m_valid && m_reachable; }
    int trailCount() const { return m_trail.size(); }

    /* b40-c01：画布左下角提示牌上的文字（可解时为空串）。离屏用例靠它断言
     * 「不可解时提示的是末端不可解，而不是整块空白」。 */
    QString statusText() const;
    /* 臂形实际可用的绘制区（已让开画布内浮层），离屏用例据此判断像素在画布内。 */
    QRectF plotRect() const { return m_plotRect; }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QPointF worldToScreen(const QPointF &world) const;
    /* v3 P2（b38-c05）：静态底图三件（网格、坐标轴＋刻度、基座）拆成独立函数，
     * 有无姿态回读都要画——没数据时只把臂形换成占位，不整块空白。 */
    void paintGrid(QPainter &painter, const QRectF &plot);
    void paintAxes(QPainter &painter, const QRectF &plot);
    void paintBases(QPainter &painter);
    void paintBaseLabels(QPainter &painter);
    void paintPlaceholder(QPainter &painter);
    /* b40-c01：full=true 画完整臂形（上臂＋前臂＋末端）；full=false 只画两段上臂
     * 与肘关节，给「正解无解」的位形用，保证臂形不整块消失。 */
    void paintArms(QPainter &painter, bool full);
    /* b40-c01：实际显示窗口＝静态窗口 ∪ 当前位形几何（肘点、可解时的末端），
     * 保证低位/大张角的臂形不被画布下沿裁掉；正常位形下就等于静态窗口。 */
    QRectF viewWorldRect() const;

    bool m_valid = false;
    bool m_reachable = false;
    bool m_hasTip = false;
    double m_angleA = 0.0;
    double m_angleB = 0.0;
    double m_tipX = 0.0;
    double m_tipY = 0.0;
    /* 末端轨迹：最近 ≤200 个点，淡色痕迹。 */
    QList<QPointF> m_trail;

    /* 世界坐标窗口（cm），x 向右、y 向上，两基座在 (±4, 0)。b40-c01 起下沿由
     * −3.0 扩到 −4.5，覆盖最低 −4 cm 的肘点。 */
    QRectF m_worldRect;
    /* b40-c01：当帧实际使用的窗口（m_worldRect 或其按位形扩张后的结果）。 */
    QRectF m_viewRect;
    /* b38-c04：可用绘制区（已让开画布内浮层），占位文字与臂形都以此为准。 */
    QRectF m_plotRect;
    double m_scale = 12.0;
    QPointF m_worldCenter;
    QPointF m_screenCenter;
};

#endif // POSEVIEW_H