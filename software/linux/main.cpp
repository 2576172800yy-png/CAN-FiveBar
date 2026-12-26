#include <QtWidgets>
#include <functional>
#include "geometry.h"
#include "transport.h"

class WorkArea : public QWidget {
public:
    Arm::Setup setup{};
    Arm::Pose actual{}, draft{};
    QPointF target;
    QVector<QPointF> vertices, trail;
    bool calibrated=false, adjusting=false, hasTarget=false;
    int dragging=-1;
    std::function<void(QPointF)> tap, drag;

    WorkArea() {setMinimumSize(560,330);setMouseTracking(true);}
    void rebuild() { background=QPixmap();update(); }
protected:
    void resizeEvent(QResizeEvent *) override {rebuild();}
    void mousePressEvent(QMouseEvent *e) override {
        if(e->button()==Qt::LeftButton&&tap)tap(world(e->pos()));
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        if((e->buttons()&Qt::LeftButton)&&dragging>=0&&drag)drag(world(e->pos()));
    }
    void mouseReleaseEvent(QMouseEvent *) override {dragging=-1;}
    void paintEvent(QPaintEvent *) override {
        if(background.isNull())paintBackground();
        QPainter painter(this);
        painter.drawPixmap(0,0,background);
        painter.setRenderHint(QPainter::Antialiasing);
        stroke(painter,vertices,QColor("#85557c"),3,Qt::DashLine);
        stroke(painter,trail,QColor("#19825e"),3);
        for(const QPointF &p:vertices)dot(painter,p,4,QColor("#85557c"));
        if(hasTarget&&!adjusting)dot(painter,target,7,QColor("#704c92"));
        const Arm::Pose &pose=adjusting?draft:actual;
        const QColor armColor[]={QColor("#bd5c3a"),QColor("#087b8d")};
        if(adjusting){
            QPointF tips[2];
            if(Arm::circles(pose.elbow[0],7,pose.elbow[1],7,tips)){
                const QPointF other=Arm::distance(tips[0],pose.tip)<.01?tips[1]:tips[0];
                stroke(painter,{pose.elbow[0],other,pose.elbow[1]},QColor("#73948a"),2,Qt::DashLine);
                dot(painter,other,9,QColor("#fafffc"));
            }
        }
        for(int i=0;i<2;++i){
            if(calibrated||adjusting){
                stroke(painter,{Arm::base[i],pose.elbow[i]},armColor[i],7);
                if(pose.valid)stroke(painter,{pose.elbow[i],pose.tip},armColor[i],5);
                dot(painter,pose.elbow[i],adjusting?12:7,armColor[i]);
            }
            dot(painter,Arm::base[i],15,QColor("#23463e"));
            painter.setPen(Qt::white);
            painter.drawText(QRectF(pixel(Arm::base[i])-QPointF(14,14),QSizeF(28,28)),
                             Qt::AlignCenter,i?QStringLiteral("B"):QStringLiteral("A"));
        }
        if(pose.valid&&(calibrated||adjusting))dot(painter,pose.tip,8,QColor("#f0b94a"));
    }
private:
    QPixmap background;
    double zoom()const{return (adjusting?18.0:33.0)*height()/367.0;}
    QPointF origin()const{
        const double y=adjusting?height()*.5:Arm::forward(setup,setup.origin).tip.y()<0?height()*.11:height()*.89;
        return {width()*.5,y};
    }
    QPointF world(QPointF p)const{
        const QPointF offset=(p-origin())/zoom();
        return {offset.x(),-offset.y()};
    }
    QPointF pixel(QPointF p)const{return origin()+QPointF(p.x(),-p.y())*zoom();}
    void paintBackground(){
        background=QPixmap(size());
        background.fill(QColor(adjusting?"#eef3f1":"#e2e6e5"));
        QPainter painter(&background);
        if(calibrated&&!adjusting){
            const int cell=4;
            for(int y=0;y<height();y+=cell){
                int start=-1;
                for(int x=0;x<=width()+cell;x+=cell){
                    Arm::Pose pose{};
                    const bool reachable=x<width()&&Arm::inverse(setup,world(QPointF(x+2,y+2)),pose);
                    if(reachable&&start<0)start=x;
                    if(!reachable&&start>=0){
                        painter.fillRect(start,y,x-start,cell,QColor("#76ce96"));start=-1;
                    }
                }
            }
        }
        painter.setPen(QColor(46,77,66,29));
        for(double x=std::fmod(origin().x(),zoom());x<width();x+=zoom())
            painter.drawLine(QPointF(x,0),QPointF(x,height()));
        for(double y=std::fmod(origin().y(),zoom());y<height();y+=zoom())
            painter.drawLine(QPointF(0,y),QPointF(width(),y));
        painter.setPen(QColor("#788f85"));
        painter.drawLine(QPointF(0,origin().y()),QPointF(width(),origin().y()));
        painter.drawLine(QPointF(origin().x(),0),QPointF(origin().x(),height()));
        painter.drawText(QPointF(origin().x()+7,17),QStringLiteral("Y"));
        painter.drawText(QPointF(width()-23,origin().y()-7),QStringLiteral("X"));
    }
    void stroke(QPainter &p,const QVector<QPointF> &points,QColor color,int width,Qt::PenStyle style=Qt::SolidLine)const{
        if(points.size()<2)return;
        QPolygonF polygon;
        for(const QPointF &point:points)polygon<<pixel(point);
        p.setPen(QPen(color,width,style,Qt::RoundCap,Qt::RoundJoin));
        p.drawPolyline(polygon);
    }
    void dot(QPainter &p,QPointF point,int r,QColor color)const{
        p.setPen(QPen(Qt::white,2));p.setBrush(color);
        p.drawEllipse(pixel(point),r,r);
    }
};

class Console : public QWidget {
public:
    Console(const QString &iface,bool demo):link(iface,demo) {
        setWindowTitle(QStringLiteral("五杆机械臂"));
        resize(1024,600);
        setStyleSheet(QStringLiteral(
          "QWidget{font-size:16px;color:#152b28;background:#f1f5f3}"
          "QFrame#card{background:white;border:1px solid #cfddd7;border-radius:9px}"
          "QFrame#card QLabel,QStackedWidget,QWidget#panel{background:transparent}"
          "QPushButton,QComboBox,QDoubleSpinBox{min-height:42px;border:1px solid #c7d8d0;border-radius:7px;background:white;padding:0 8px}"
          "QPushButton:checked{background:#dcede5;border-color:#7cb39d}"
          "QPushButton:disabled,QComboBox:disabled,QDoubleSpinBox:disabled{color:#92a39d;background:#f1f5f3}"
          "QPushButton#primary:enabled{color:white;background:#146a50;border-color:#146a50}"
          "QPushButton#stop:enabled{color:#963b2f;background:#fff1ee;border-color:#e8b4a8}"));
        auto *layout=new QVBoxLayout(this);
        layout->setContentsMargins(14,10,14,8); layout->setSpacing(8);
        auto *header=new QHBoxLayout;
        auto *title=new QLabel(QStringLiteral("五杆机械臂"));
        title->setStyleSheet(QStringLiteral("font-size:25px;font-weight:bold"));
        connection=new QLabel;
        header->addWidget(title);header->addStretch();header->addWidget(connection);
        layout->addLayout(header);
        auto *body=new QHBoxLayout;
        auto *board=new QFrame;board->setObjectName("card");
        auto *boardLayout=new QVBoxLayout(board);boardLayout->setContentsMargins(8,6,8,6);
        coordinates=new QLabel;
        auto *boardHead=new QHBoxLayout;
        boardHead->addWidget(new QLabel(QStringLiteral("工作平面")));boardHead->addStretch();
        boardHead->addWidget(coordinates);
        boardLayout->addLayout(boardHead);
        boardLayout->addWidget(&work,1);
        legend=new QLabel(QStringLiteral("浅绿可选   浅灰不可选   杆长 4 + 7 cm · 轴距 10 cm"));
        boardLayout->addWidget(legend);
        body->addWidget(board,1);
        auto *card=new QFrame;card->setObjectName("card");card->setFixedWidth(300);
        auto *controls=new QVBoxLayout(card);controls->setContentsMargins(10,10,10,10);
        auto *tabs=new QHBoxLayout;
        const QString names[]={QStringLiteral("定位"),QStringLiteral("画线"),QStringLiteral("标定")};
        for(int i=0;i<3;++i){
            tab[i]=button(names[i]);tab[i]->setCheckable(true);tabs->addWidget(tab[i]);
            connect(tab[i],&QPushButton::clicked,this,[this,i]{setMode(i);});
        }
        controls->addLayout(tabs);
        pages=new QStackedWidget;
        controls->addWidget(pages,1);
        buildPages();
        body->addWidget(card);
        layout->addLayout(body,1);
        auto *footer=new QHBoxLayout;
        message=new QLabel;
        message->setWordWrap(true);
        angles=new QLabel;
        stopButton=button(QStringLiteral("停止"));stopButton->setObjectName("stop");
        stopButton->setMinimumWidth(88);
        footer->addWidget(message,1);footer->addWidget(angles);footer->addWidget(stopButton);
        layout->addLayout(footer);
        connect(stopButton,&QPushButton::clicked,this,[this]{link.stop();updateDisplay();});
        work.tap=[this](QPointF point){handleTap(point);};
        work.drag=[this](QPointF point){
            const int i=work.dragging;
            if(mode==2&&i>=0)spin[i]->setValue(Arm::angle(Arm::base[i],point));
        };
        if(demo){
            work.setup={100,80,0,QPoint(0,0),{0,1}};
            work.calibrated=Arm::calibrate(work.setup);
        }
        setMode(1);
        auto *timer=new QTimer(this);
        timer->setTimerType(Qt::PreciseTimer);
        connect(timer,&QTimer::timeout,this,[this]{tick();});
        timer->start(5);
        updateDisplay();
    }
protected:
    void keyPressEvent(QKeyEvent *e) override {
        if(e->key()==Qt::Key_Escape){link.stop();updateDisplay();return;}
        QWidget::keyPressEvent(e);
    }
private:
    MotorLink link;
    WorkArea work;
    QStackedWidget *pages;
    QLabel *connection,*coordinates,*legend,*message=nullptr,*angles,*targetText,*lineInfo;
    QPushButton *tab[3],*moveButton,*loadButton,*editButton,*runButton,*stopButton,*confirmButton,*sideButton;
    QComboBox *examples,*corner,*speed;
    QDoubleSpinBox *spin[2];
    Arm::Setup proposal{100,80,0,QPoint(0,0),{0,1}};
    QVector<QPointF> line;
    int mode=1, lastState=-1, paintCounter=0;
    unsigned generation=0;
    bool editing=false, drawingRun=false;
    QString hint;

    QPushButton *button(const QString &text,bool primary=false) {
        auto *result=new QPushButton(text);
        if(primary)result->setObjectName("primary");
        return result;
    }
    QVBoxLayout *panel() {
        auto *widget=new QWidget;widget->setObjectName("panel");pages->addWidget(widget);
        auto *layout=new QVBoxLayout(widget);layout->setContentsMargins(0,6,0,0);layout->setSpacing(7);
        return layout;
    }
    void buildPages() {
        auto *point=panel();
        targetText=new QLabel(QStringLiteral("目标 X —  Y —"));
        point->addWidget(targetText);
        point->addWidget(new QLabel(QStringLiteral("点击浅绿色区域选择目标")));
        point->addStretch();
        moveButton=button(QStringLiteral("移动到目标"),true);point->addWidget(moveButton);
        connect(moveButton,&QPushButton::clicked,this,[this]{sendPlan({work.target},false);});

        auto *path=panel();
        examples=new QComboBox;examples->addItems({QStringLiteral("直线"),QStringLiteral("L 形"),QStringLiteral("三角形"),
                       QStringLiteral("矩形"),QStringLiteral("折线"),QStringLiteral("波形")});
        examples->setCurrentIndex(3);
        auto *choice=new QFormLayout;
        choice->addRow(QStringLiteral("示例"),examples);
        path->addLayout(choice);
        auto *select=new QHBoxLayout;
        loadButton=button(QStringLiteral("载入示例"));editButton=button(QStringLiteral("手动画线"));
        select->addWidget(loadButton);select->addWidget(editButton);path->addLayout(select);
        auto *options=new QFormLayout;
        corner=new QComboBox;corner->addItems({QStringLiteral("保留线段"),QStringLiteral("平滑圆角")});
        speed=new QComboBox;
        for(double value:{0.5,0.8,1.0,1.5,2.0})
            speed->addItem(QStringLiteral("%1 cm/s").arg(value,0,'f',1),value);
        speed->setCurrentIndex(1);
        options->addRow(QStringLiteral("拐角"),corner);options->addRow(QStringLiteral("速度"),speed);
        path->addLayout(options);
        lineInfo=new QLabel;lineInfo->setWordWrap(true);path->addWidget(lineInfo);
        path->addStretch();
        runButton=button(QStringLiteral("运行线条"),true);path->addWidget(runButton);
        connect(loadButton,&QPushButton::clicked,this,[this]{loadExample();});
        connect(editButton,&QPushButton::clicked,this,[this]{
            if(editing&&line.size()<2){hint=QStringLiteral("至少选择两个点");updateDisplay();return;}
            if(!editing){line.clear();work.trail.clear();}
            editing=!editing;hint.clear();updateDisplay();
        });
        connect(corner,static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
                this,[this](int){updateDisplay();});
        connect(runButton,&QPushButton::clicked,this,[this]{sendPlan(line,true);});

        auto *cal=panel();
        auto *instruction=new QLabel(QStringLiteral("对照实物拖动肘关节或微调角度\n向右为 0°，向上为 +90°"));
        instruction->setWordWrap(true);cal->addWidget(instruction);
        for(int i=0;i<2;++i){
            cal->addWidget(new QLabel(i?QStringLiteral("B 近端杆角度"):QStringLiteral("A 近端杆角度")));
            auto *row=new QHBoxLayout;
            auto *less=button(QStringLiteral("−"));auto *more=button(QStringLiteral("+"));
            less->setMinimumWidth(60);more->setMinimumWidth(60);
            spin[i]=new QDoubleSpinBox;spin[i]->setRange(-180,180);spin[i]->setDecimals(1);
            spin[i]->setButtonSymbols(QAbstractSpinBox::NoButtons);
            spin[i]->setAlignment(Qt::AlignCenter);
            row->addWidget(less);row->addWidget(spin[i],1);row->addWidget(more);cal->addLayout(row);
            connect(less,&QPushButton::clicked,this,[this,i]{spin[i]->setValue(spin[i]->value()-1);});
            connect(more,&QPushButton::clicked,this,[this,i]{spin[i]->setValue(spin[i]->value()+1);});
            connect(spin[i],static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged),
                    this,[this](double){readDraft();});
        }
        sideButton=button(QStringLiteral("切换末端交点"));cal->addWidget(sideButton);
        cal->addStretch();
        auto *finish=new QHBoxLayout;
        auto *cancel=button(QStringLiteral("取消"));
        confirmButton=button(QStringLiteral("确认姿态"),true);
        finish->addWidget(cancel);finish->addWidget(confirmButton);cal->addLayout(finish);
        connect(sideButton,&QPushButton::clicked,this,[this]{proposal.side=1-proposal.side;readDraft();});
        connect(cancel,&QPushButton::clicked,this,[this]{setMode(1);});
        connect(confirmButton,&QPushButton::clicked,this,[this]{
            if(!link.online()||link.busy()||!Arm::within(link.encoder))return;
            proposal.origin=link.encoder;
            if(!Arm::calibrate(proposal))return;
            work.setup=proposal;work.calibrated=true;work.hasTarget=false;line.clear();work.trail.clear();
            setMode(1);hint=QStringLiteral("已按当前编码器读数标定");updateDisplay();
        });
    }

    void setMode(int selected){
        if(link.busy())return;
        mode=selected; editing=false; hint.clear(); work.adjusting=mode==2;
        work.dragging=-1;
        for(int i=0;i<3;++i)tab[i]->setChecked(i==mode);
        pages->setCurrentIndex(mode);
        if(mode==2){
            if(work.calibrated){
                const auto pose=Arm::forward(work.setup,link.encoder);
                proposal.a=std::remainder(pose.a,360.0);
                proposal.b=std::remainder(pose.b,360.0);
                proposal.side=work.setup.side;
            }
            QSignalBlocker a(spin[0]),b(spin[1]);
            spin[0]->setValue(proposal.a);spin[1]->setValue(proposal.b);
            readDraft();
        }
        work.rebuild();
        updateDisplay();
    }
    void readDraft(){
        proposal.a=spin[0]->value();proposal.b=spin[1]->value();
        proposal.origin=link.encoder;
        work.draft=Arm::forward(proposal,proposal.origin);
        if(message)updateDisplay();
    }
    void handleTap(QPointF p){
        if(link.busy())return;
        if(mode==2){
            const double a=Arm::distance(p,work.draft.elbow[0]);
            const double b=Arm::distance(p,work.draft.elbow[1]);
            if(qMin(a,b)<1.1){work.dragging=a<b?0:1;return;}
            QPointF tips[2];
            if(Arm::circles(work.draft.elbow[0],7,work.draft.elbow[1],7,tips))
                for(int i=0;i<2;++i)if(Arm::distance(tips[i],p)<.85){proposal.side=i;readDraft();break;}
            return;
        }
        Arm::Pose candidate{};
        if(!work.calibrated||!Arm::inverse(work.setup,p,candidate)){
            hint=QStringLiteral("请选择浅绿色工作区");updateDisplay();return;
        }
        hint.clear();
        if(mode==0){work.target=p;work.hasTarget=true;}
        if(mode==1&&editing&&line.size()<64&&(line.isEmpty()||Arm::distance(line.last(),p)>.04))
            line<<p;
        updateDisplay();
    }
    void loadExample(){
        const QVector<QVector<QPointF>> shapes={{{-.9,0},{.9,0}},
            {{-1.5,-.6},{-1.5,.8},{1.5,.8}},{{-1.5,-.8},{0,1},{1.5,-.8},{-1.5,-.8}},
            {{-1.6,-.9},{-1.6,.9},{1.6,.9},{1.6,-.9},{-1.6,-.9}},
            {{-2,-.7},{-1,.8},{0,-.7},{1,.8},{2,-.7}},
            {{-2,0},{-1.5,.5},{-1,0},{-.5,-.5},{0,0},{.5,.5},{1,0},{1.5,-.5},{2,0}}};
        const QPointF anchor=Arm::forward(work.setup,work.setup.origin).tip;
        for(double scale:{1.0,.8,.6,.4}){
            for(double offset:{0.0,-.5,.5,-1.0,1.0,-1.5,1.5}){
                QVector<QPointF> points;
                for(const auto &p:shapes[examples->currentIndex()])points<<anchor+QPointF(p.x()*scale,p.y()*scale+offset);
                if(Arm::plan(work.setup,work.setup.origin,points,.8,false).points.isEmpty()||
                   Arm::plan(work.setup,work.setup.origin,points,.8,true).points.isEmpty())continue;
                line=points;editing=false;work.trail.clear();hint=QStringLiteral("已载入示例");
                updateDisplay();return;
            }
        }
        hint=QStringLiteral("标定位置附近放不下该示例，可手动画线");updateDisplay();
    }
    void sendPlan(const QVector<QPointF> &points,bool path){
        if(!work.calibrated||!link.online()||link.busy())return;
        const auto plan=Arm::plan(work.setup,link.encoder,points,speed->currentData().toDouble(),
                                  path&&corner->currentIndex()==1);
        if(plan.points.isEmpty()){
            hint=QStringLiteral("轨迹不可达、过长或接近限位，请调整目标或速度");updateDisplay();return;
        }
        if(link.start(plan.points,plan.step)){
            hint.clear();drawingRun=path;work.trail.clear();lastState=-1;
            updateDisplay();
        }
    }
    void tick(){
        link.tick();
        if(generation!=link.generation){
            generation=link.generation;
            work.calibrated=false;work.hasTarget=false;line.clear();work.trail.clear();hint.clear();
            work.rebuild();
        }
        if(++paintCounter%8==0||lastState!=link.state){
            lastState=link.state;
            updateDisplay();
        }
    }
    void updateDisplay(){
        const bool online=link.online(),busy=link.busy(),ready=online&&work.calibrated&&!busy;
        connection->setText(online?QStringLiteral("电机板在线"):QStringLiteral("等待电机板"));
        static const QString states[]={QStringLiteral("就绪"),QStringLiteral("正在执行"),QStringLiteral("正在到位"),
            QStringLiteral("已到位"),QStringLiteral("轨迹无效"),QStringLiteral("失联停机"),
            QStringLiteral("跟踪误差过大"),QStringLiteral("到位超时")};
        QString status=hint.isEmpty()?link.notice:hint;
        if(busy&&status.isEmpty())status=link.state==1||link.state==2?states[link.state]:QStringLiteral("正在上传轨迹");
        else if(status.isEmpty()&&link.state>=3)status=states[link.state];
        if(status.isEmpty())status=online&&!work.calibrated?QStringLiteral("请对照实物完成标定"):states[0];
        message->setText(status);
        for(auto *button:tab)button->setEnabled(!busy);
        stopButton->setEnabled(online);
        moveButton->setEnabled(ready&&work.hasTarget);
        loadButton->setEnabled(ready);editButton->setEnabled(ready);
        runButton->setEnabled(ready&&!editing&&line.size()>=2);
        for(auto *combo:{examples,corner,speed})combo->setEnabled(!busy);
        confirmButton->setEnabled(online&&!busy&&Arm::within(link.encoder)&&Arm::calibrate(proposal));
        targetText->setText(work.hasTarget?QStringLiteral("目标 X %1  Y %2 cm").arg(work.target.x(),0,'f',2).arg(work.target.y(),0,'f',2):
                             QStringLiteral("目标 X —  Y —"));
        lineInfo->setText(editing?QStringLiteral("已选 %1 点，点画布添加").arg(line.size()):
                                   QStringLiteral("共 %1 个顶点").arg(line.size()));
        editButton->setText(editing?QStringLiteral("完成画线"):QStringLiteral("手动画线"));
        legend->setText(mode==2?QStringLiteral("拖动彩色肘关节 · 黄色为所选末端"):
                                 QStringLiteral("浅绿可选   浅灰不可选   杆长 4 + 7 cm · 轴距 10 cm"));
        work.actual=work.calibrated?Arm::forward(work.setup,link.encoder):Arm::Pose{};
        work.vertices=mode==1?(corner->currentIndex()==1&&!editing?Arm::rounded(line):line):QVector<QPointF>();
        if(drawingRun&&link.state==1&&work.actual.valid&&
           (work.trail.isEmpty()||Arm::distance(work.trail.last(),work.actual.tip)>.025)){
            if(work.trail.size()<2048)work.trail<<work.actual.tip;
        }
        const Arm::Pose pose=mode==2?work.draft:work.actual;
        coordinates->setText(pose.valid?QStringLiteral("X %1   Y %2 cm").arg(pose.tip.x(),0,'f',2).arg(pose.tip.y(),0,'f',2):
                              QStringLiteral("X —   Y —"));
        angles->setText(pose.valid?QStringLiteral("A %1°   B %2°").arg(pose.a,0,'f',1).arg(pose.b,0,'f',1):QStringLiteral("A —   B —"));
        work.update();
    }
};

int main(int argc,char **argv) {
    QApplication app(argc,argv);
    QCommandLineParser parser;
    parser.addHelpOption();
    QCommandLineOption demo("demo",QStringLiteral("Use simulated encoder feedback"));
    QCommandLineOption iface("can",QStringLiteral("SocketCAN interface"),QStringLiteral("name"),"can0");
    QCommandLineOption windowed("windowed",QStringLiteral("Use a 1024 x 600 window"));
    parser.addOptions({demo,iface,windowed});
    parser.process(app);
    Console screen(parser.value(iface),parser.isSet(demo));
    if(parser.isSet(windowed))screen.show();
    else screen.showFullScreen();
    return app.exec();
}
