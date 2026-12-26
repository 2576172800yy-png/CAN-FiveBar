QT += widgets
CONFIG += c++11 console
TEMPLATE = app
TARGET = qt-interaction-test
DESTDIR = $$OUT_PWD
OBJECTS_DIR = $$OUT_PWD/obj
MOC_DIR = $$OUT_PWD/moc

UI_DIR = $$clean_path($$PWD/..)
PROJECT_DIR = $$clean_path($$UI_DIR/..)
LINUX_DIR = $$PROJECT_DIR/linux-master

SOURCES += \
    $$PWD/qt_interaction_test.cpp \
    $$UI_DIR/mainwindow.cpp \
    $$UI_DIR/jointcontroller.cpp \
    $$UI_DIR/trendwidget.cpp \
    $$UI_DIR/realjointworker.cpp \
    $$LINUX_DIR/core/joint_master.c \
    $$LINUX_DIR/core/joint_core.c \
    $$LINUX_DIR/tests/fake_soem.c

HEADERS += \
    $$UI_DIR/mainwindow.h \
    $$UI_DIR/jointcontroller.h \
    $$UI_DIR/trendwidget.h \
    $$UI_DIR/realjointworker.h \
    $$LINUX_DIR/core/joint_master.h \
    $$LINUX_DIR/core/joint_core.h \
    $$LINUX_DIR/tests/fake_soem.h

INCLUDEPATH += \
    $$UI_DIR \
    $$LINUX_DIR/core \
    $$LINUX_DIR/tests \
    $$LINUX_DIR/third_party/SOEM-v1.4.0/soem \
    $$LINUX_DIR/third_party/SOEM-v1.4.0/osal \
    $$LINUX_DIR/third_party/SOEM-v1.4.0/osal/linux \
    $$LINUX_DIR/third_party/SOEM-v1.4.0/oshw/linux

DEFINES += _GNU_SOURCE
LIBS += -pthread -lrt
