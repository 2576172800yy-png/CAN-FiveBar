#pragma once
#include <QByteArray>
#include <QElapsedTimer>
#include <QPoint>
#include <QString>
#include <QVector>
#include "arm_can_protocol.h"

#ifdef Q_OS_LINUX
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

class MotorLink {
public:
    QPoint encoder;
    int state=0, index=0;
    unsigned generation=0;
    QString notice;

    explicit MotorLink(QString interfaceName,bool simulation): iface(interfaceName),demo(simulation) {
        clock.start();
    }
    ~MotorLink() {
        if(busy()) stop();
#ifdef Q_OS_LINUX
        if(fd>=0) ::close(fd);
#endif
    }
    bool online() const { return demo||(fresh(statusAt)&&fresh(encoderAt)); }
    bool busy() const { return phase||state==1||state==2||clock.elapsed()<stopUntil; }
    bool start(const QVector<QPoint> &points,int stepMs) {
        if(!online()||busy()||points.size()<2||points.size()>ARM_CAPACITY)return false;
        buffer=points; step=stepMs; next=0; index=0; notice.clear();
        if(demo){
            state=1; sentAt=clock.elapsed();
        } else {
            if(++token==0)++token;
            phase=1; retries=0; sentAt=-100;
        }
        return true;
    }
    void stop() {
        if(!demo){
            send(ARM_STOP,0,nullptr);
            stopUntil=clock.elapsed()+1000;
            stopSentAt=clock.elapsed();
        }
        phase=0;
        if(demo)state=0;
        notice=QStringLiteral("已请求停止");
    }
    void tick() {
        const qint64 now=clock.elapsed();
        if(demo) {
            if(state==1) {
                index=qMin(int(buffer.size())-1,int((now-sentAt)/step));
                encoder=buffer[index];
                if(index==buffer.size()-1)state=3;
            }
            return;
        }
#ifdef Q_OS_LINUX
        if(fd<0&&now-openAt>=750) {
            openAt=now;
            const unsigned int interfaceIndex=if_nametoindex(iface.toLocal8Bit().constData());
            if(interfaceIndex) {
                fd=::socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK,CAN_RAW);
                if(fd>=0) {
                    // CAN_ERR_FLAG in the mask selects error subscriptions on Linux 4.1.
                    const canid_t dataMask=CAN_EFF_FLAG|CAN_RTR_FLAG|CAN_SFF_MASK;
                    const struct can_filter filters[]={{ARM_ENCODERS,dataMask},
                        {ARM_STATUS,dataMask},{ARM_ACK,dataMask}};
                    sockaddr_can address{};
                    address.can_family=AF_CAN;
                    address.can_ifindex=int(interfaceIndex);
                    if(::setsockopt(fd,SOL_CAN_RAW,CAN_RAW_FILTER,filters,sizeof(filters))<0||
                       ::bind(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))<0) {
                        ::close(fd); fd=-1;
                    }
                }
            }
        }
        if(fd>=0) {
            // If STOP cannot get onto the bus, the motor board still loses its lease.
            if(now<stopUntil){
                if(now-stopSentAt>=100){send(ARM_STOP,0,nullptr);stopSentAt=now;}
            } else if(now-heartbeatAt>=150){
                const uint8_t rev=ARM_CAN_REV;
                send(ARM_HEARTBEAT,1,&rev);
                heartbeatAt=now;
            }
            can_frame frame{};
            for(int read=0;read<64;++read){
                if(::recv(fd,&frame,sizeof(frame),MSG_DONTWAIT)!=int(sizeof(frame)))break;
                if(frame.can_dlc==8)receive(frame.can_id,frame.data,now);
            }
        }
#endif
        if(online()!=wasOnline){
            wasOnline=online();
            if(!wasOnline){
                stop();
                state=0;
                ++generation;
                notice=QStringLiteral("CAN 反馈中断，请重新标定");
            }
        }
        if(phase==4) {
            if(state==1||state==2||clock.elapsed()-sentAt>=180)phase=0;
            return;
        }
        if(!phase||!online()||now-sentAt<65)return;
        if(++retries>5){
            stop();
            notice=QStringLiteral("轨迹上传超时");
            return;
        }
        uint8_t payload[8]={};
        arm_put16(payload,token);
        if(phase==1){
            arm_put16(payload+2,uint16_t(buffer.size()));
            arm_put16(payload+4,uint16_t(step));
            send(ARM_BEGIN,6,payload);
        } else if(phase==2){
            arm_put16(payload+2,uint16_t(next));
            arm_put16(payload+4,uint16_t(buffer[next].x()));
            arm_put16(payload+6,uint16_t(buffer[next].y()));
            send(ARM_POINT,8,payload);
        } else {
            send(ARM_START,2,payload);
        }
        sentAt=now;
    }
private:
    QString iface;
    bool demo, wasOnline=false;
    int fd=-1, phase=0, step=40, next=0, retries=0;
    uint16_t token=0;
    uint32_t uptime=0;
    qint64 statusAt=-1000,encoderAt=-1000,openAt=-1000,heartbeatAt=-1000,sentAt=-1000;
    qint64 stopUntil=0,stopSentAt=-1000;
    QElapsedTimer clock;
    QVector<QPoint> buffer;
    bool fresh(qint64 time) const { return time>=0&&clock.elapsed()-time<450; }

    void send(unsigned id,int len,const uint8_t *data) {
#ifdef Q_OS_LINUX
        if(fd<0)return;
        can_frame frame{};
        frame.can_id=id;
        frame.can_dlc=uint8_t(len);
        for(int i=0;i<len;++i)frame.data[i]=data[i];
        ::send(fd,&frame,sizeof(frame),MSG_DONTWAIT);
#else
        Q_UNUSED(id); Q_UNUSED(len); Q_UNUSED(data);
#endif
    }
    void receive(unsigned id,const uint8_t *d,qint64 now) {
        if(id==ARM_ENCODERS) {
            encoder=QPoint(int32_t(arm_u32(d)),int32_t(arm_u32(d+4)));
            encoderAt=now;
        } else if(id==ARM_STATUS&&d[7]==ARM_CAN_REV&&d[6]<=7) {
            const uint32_t time=arm_u32(d);
            if(statusAt>=0&&time<uptime){
                ++generation;
                stop();
                notice=QStringLiteral("电机板已重启，请重新标定");
            }
            uptime=time;
            statusAt=now;
            index=arm_u16(d+4);
            state=d[6];
        } else if(id==ARM_ACK&&phase>=1&&phase<=3&&arm_u16(d)==token&&d[2]==phase) {
            if(d[3]){
                stop();
                notice=QStringLiteral("电机板拒绝轨迹");
                return;
            }
            if(phase==1){
                if(arm_u16(d+4)!=0)return;
                phase=2;
            } else if(phase==2) {
                if(arm_u16(d+4)!=next+1)return;
                if(++next==buffer.size())phase=3;
            } else {
                phase=4;
            }
            retries=0;
            sentAt=phase==4?now:-100;
        }
    }
};
