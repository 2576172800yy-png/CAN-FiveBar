QT += widgets
CONFIG += c++11 console
TEMPLATE = app
TARGET = ui-smoke

UI_DIR = $$clean_path($$PWD/..)
PROJECT_DIR = $$clean_path($$UI_DIR/..)

SOURCES += \
    $$PWD/ui_smoke.cpp \
    $$UI_DIR/mainwindow.cpp \
    $$UI_DIR/jointcontroller.cpp \
    $$UI_DIR/trendwidget.cpp \
    $$UI_DIR/realjointworker.cpp

HEADERS += \
    $$UI_DIR/mainwindow.h \
    $$UI_DIR/jointcontroller.h \
    $$UI_DIR/trendwidget.h \
    $$UI_DIR/realjointworker.h

INCLUDEPATH += $$PROJECT_DIR/linux-master/core
LIBS += -L$$PROJECT_DIR/linux-master/build -ljointmaster -lsoem -pthread -lrt
PRE_TARGETDEPS += \
    $$PROJECT_DIR/linux-master/build/libjointmaster.a \
    $$PROJECT_DIR/linux-master/build/libsoem.a


