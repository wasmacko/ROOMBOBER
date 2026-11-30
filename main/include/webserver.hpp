#pragma once
#include <cstdint>

extern volatile uint8_t autoMode;

void webLog(const char* fmt, ...);

class WebServer {
public:
    static void start();
};