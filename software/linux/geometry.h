#pragma once
#include <QPointF>
#include <QVector>
#include <QtMath>
#include <cmath>
#include "arm_can_protocol.h"

namespace Arm {
const QPointF base[] = {{-5,0},{5,0}};
struct Setup { double a, b; int side; QPoint origin; int branch[2]; };
struct Pose { QPointF elbow[2], tip; double a,b; bool valid; };
struct Plan { QVector<QPoint> points; int step = 40; };

inline double distance(QPointF a,QPointF b) {return std::hypot(a.x()-b.x(),a.y()-b.y());}
inline double angle(QPointF a,QPointF b) {return qRadiansToDegrees(std::atan2(b.y()-a.y(),b.x()-a.x()));}
inline bool circles(QPointF a,double ra,QPointF b,double rb,QPointF *out) {
    const QPointF delta=b-a;
    const double d=distance(a,b);
    if(d<=0||d>ra+rb||d<qAbs(ra-rb))return false;
    const double along=(ra*ra-rb*rb+d*d)/(2*d);
    const double h=std::sqrt(qMax(0.0,ra*ra-along*along));
    const QPointF center=a+delta*(along/d), offset(-delta.y()*h/d,delta.x()*h/d);
    out[0]=center+offset; out[1]=center-offset;
    return true;
}
inline Pose forward(const Setup &setup,const QPoint &enc) {
    Pose pose{};
    pose.a=setup.a-(double(enc.x())-setup.origin.x())*360/3432;
    pose.b=setup.b-(double(enc.y())-setup.origin.y())*360/3432;
    const double angles[]={pose.a,pose.b};
    for(int i=0;i<2;++i){
        const double t=qDegreesToRadians(angles[i]);
        pose.elbow[i]=base[i]+QPointF(4*std::cos(t),4*std::sin(t));
    }
    QPointF tips[2];
    pose.valid=circles(pose.elbow[0],7,pose.elbow[1],7,tips);
    if(pose.valid)pose.tip=tips[setup.side];
    return pose;
}
inline bool inverse(const Setup &setup,QPointF tip,Pose &pose) {
    for(int i=0;i<2;++i){
        const double r=distance(base[i],tip);
        QPointF elbows[2];
        if(r<3.15||r>10.85||!circles(base[i],4,tip,7,elbows))return false;
        pose.elbow[i]=elbows[setup.branch[i]];
    }
    QPointF tips[2];
    const double span=distance(pose.elbow[0],pose.elbow[1]);
    if(span<.35||span>13.7||!circles(pose.elbow[0],7,pose.elbow[1],7,tips)||
       distance(tips[setup.side],tip)>.001)return false;
    pose.a=angle(base[0],pose.elbow[0]);pose.b=angle(base[1],pose.elbow[1]);
    pose.tip=tip;pose.valid=true;
    return true;
}
inline bool calibrate(Setup &setup) {
    const Pose pose=forward(setup,setup.origin);
    if(!pose.valid)return false;
    for(int i=0;i<2;++i){
        QPointF elbows[2];
        if(!circles(base[i],4,pose.tip,7,elbows))return false;
        setup.branch[i]=distance(elbows[0],pose.elbow[i])<distance(elbows[1],pose.elbow[i])?0:1;
    }
    Pose check{};
    return inverse(setup,pose.tip,check);
}
inline int wrapCount(int count,int near) {
    const int wrapped=((count+ARM_LIMIT)%3432+3432)%3432-ARM_LIMIT;
    return wrapped==-ARM_LIMIT&&near>0?ARM_LIMIT:wrapped;
}
inline bool within(QPoint p) {
    return p.x()>=-ARM_LIMIT&&p.x()<=ARM_LIMIT&&p.y()>=-ARM_LIMIT&&p.y()<=ARM_LIMIT;
}
inline QPoint counts(const Setup &setup,const Pose &pose,QPoint near) {
    return {wrapCount(setup.origin.x()+qRound((setup.a-pose.a)*3432/360),near.x()),
            wrapCount(setup.origin.y()+qRound((setup.b-pose.b)*3432/360),near.y())};
}
inline QVector<QPointF> rounded(QVector<QPointF> vertices) {
    if(vertices.size()<3)return vertices;
    for(int pass=0;pass<3;++pass){
        QVector<QPointF> next{vertices.first()};
        for(int i=1;i<vertices.size();++i){
            const QPointF a=vertices[i-1],delta=vertices[i]-a;
            next<<a+delta*.25<<a+delta*.75;
        }
        next<<vertices.last();
        vertices=next;
    }
    return vertices;
}
inline Plan plan(const Setup &setup,QPoint enc,const QVector<QPointF> &vertices,double speed,bool smooth) {
    Plan result;
    const Pose start=forward(setup,enc);
    if(!start.valid||!within(enc)||vertices.isEmpty()||speed<=0)return result;
    QVector<QVector<QPointF>> sections;
    if(distance(start.tip,vertices.first())>.001)sections.append({start.tip,vertices.first()});
    if(vertices.size()>1){
        if(smooth)sections.append(rounded(vertices));
        else for(int i=1;i<vertices.size();++i)sections.append({vertices[i-1],vertices[i]});
    }
    for(int step:{40,60,80,100}){
        QVector<QPoint> pairs{enc};
        bool valid=true;
        for(const auto &section:sections){
            QVector<double> arc{0};
            for(int i=1;i<section.size();++i)arc<<arc.last()+distance(section[i-1],section[i]);
            if(arc.last()<.001)continue;
            const int n=qMax(2,qCeil(1875*arc.last()/speed/step));
            if(pairs.size()+n+1>ARM_CAPACITY){valid=false;break;}
            int segment=1;
            for(int j=0;j<=n;++j){
                const double t=double(j)/n;
                const double along=arc.last()*t*t*t*(10+t*(-15+6*t));
                while(segment+1<arc.size()&&arc[segment]<along)++segment;
                const double span=arc[segment]-arc[segment-1];
                const double f=span>0?(along-arc[segment-1])/span:0;
                Pose pose{};
                if(!inverse(setup,section[segment-1]+(section[segment]-section[segment-1])*f,pose)){
                    valid=false;break;
                }
                const QPoint target=counts(setup,pose,pairs.last()),delta=target-pairs.last();
                if(qAbs(delta.x())>ARM_MAX_STEP||qAbs(delta.y())>ARM_MAX_STEP){valid=false;break;}
                pairs<<target;
            }
            if(!valid)break;
        }
        if(valid&&pairs.size()>1){result.points=pairs;result.step=step;return result;}
    }
    return result;
}
} // namespace Arm
