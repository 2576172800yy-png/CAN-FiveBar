QT += widgets network testlib
CONFIG += console c++11 testcase
CONFIG -= app_bundle
TEMPLATE = app
TARGET = qt-can-hold-test
DEFINES += CAN_SERVICE_BACKEND
SOURCES += test_can_hold.cpp ../../mainwindow.cpp ../../jointcontroller.cpp ../../trendwidget.cpp ../../servicejointcontroller.cpp ../../poseview.cpp ../../servicefacade.cpp
HEADERS += ../../mainwindow.h ../../jointcontroller.h ../../trendwidget.h ../../servicejointcontroller.h ../../poseview.h
