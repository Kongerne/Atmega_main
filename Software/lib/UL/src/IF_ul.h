#pragma once
#include <Arduino.h>

class IF_ultralyd {
    public: 
    int trigPin = PIN_PC2;
    int echoPin = PIN_PC3;
    double duration;
    double distance;
    void setup();
    double get_distance(); 
};