QT += widgets testlib
CONFIG += console c++11 testcase
CONFIG -= app_bundle
TEMPLATE = app
TARGET = qt-pose-low-test
SOURCES += test_pose_low.cpp ../../poseview.cpp
HEADERS += ../../poseview.h