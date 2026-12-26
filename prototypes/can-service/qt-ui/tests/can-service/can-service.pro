QT += core network testlib
CONFIG += console c++11 testcase
CONFIG -= app_bundle
TEMPLATE = app
TARGET = can-service-test
DEFINES += CAN_SERVICE_BACKEND
SOURCES += test_can_service.cpp ../../servicejointcontroller.cpp ../../servicefacade.cpp ../../jointcontroller.cpp
HEADERS += ../../servicejointcontroller.h ../../jointcontroller.h
