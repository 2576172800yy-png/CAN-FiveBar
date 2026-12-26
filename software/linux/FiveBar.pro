QT += widgets
CONFIG += c++11 release
TEMPLATE = app
TARGET = FiveBar
exists($$PWD/../stm32/src/arm_can_protocol.h) {
    INCLUDEPATH += $$PWD/../stm32/src
} else {
    INCLUDEPATH += $$PWD/../fw/src
}
SOURCES += main.cpp
HEADERS += geometry.h transport.h
