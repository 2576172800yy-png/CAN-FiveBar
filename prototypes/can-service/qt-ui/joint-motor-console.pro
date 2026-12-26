QT += widgets network
CONFIG += c++11
TEMPLATE = app
TARGET = JointMotorConsole

SOURCES += \
    main.cpp \
    mainwindow.cpp \
    jointcontroller.cpp \
    trendwidget.cpp

HEADERS += \
    mainwindow.h \
    jointcontroller.h \
    trendwidget.h

contains(CONFIG, can_service) {
    DEFINES += CAN_SERVICE_BACKEND
    SOURCES += servicejointcontroller.cpp servicefacade.cpp poseview.cpp
    HEADERS += servicejointcontroller.h poseview.h
} else:linux {
    SOURCES += realjointworker.cpp
    HEADERS += realjointworker.h
    INCLUDEPATH += $$PWD/../linux-master/core
    LIBS += -L$$PWD/../linux-master/build -ljointmaster -lsoem -pthread -lrt
    PRE_TARGETDEPS += \
        $$PWD/../linux-master/build/libjointmaster.a \
        $$PWD/../linux-master/build/libsoem.a
}
