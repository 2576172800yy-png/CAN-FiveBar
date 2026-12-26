QT += core network testlib
CONFIG += console c++11 testcase
CONFIG -= app_bundle
TEMPLATE = app
TARGET = can-stop-ack-test
DEFINES += CAN_SERVICE_BACKEND
SOURCES += test_stop_ack.cpp ../../servicejointcontroller.cpp ../../servicefacade.cpp ../../jointcontroller.cpp
HEADERS += ../../servicejointcontroller.h ../../jointcontroller.h