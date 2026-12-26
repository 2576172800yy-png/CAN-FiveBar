QT += widgets network testlib
CONFIG += console c++11 testcase
CONFIG -= app_bundle
TEMPLATE = app
TARGET = qt-ui-buttons-test
DEFINES += CAN_SERVICE_BACKEND
SOURCES += test_ui_buttons.cpp ../../mainwindow.cpp ../../jointcontroller.cpp ../../trendwidget.cpp ../../servicejointcontroller.cpp ../../poseview.cpp ../../servicefacade.cpp
HEADERS += ../../mainwindow.h ../../jointcontroller.h ../../trendwidget.h ../../servicejointcontroller.h ../../poseview.h