#pragma once
#include <Arduino.h>

class IF_ultralyd {
    public: 
    int trigPin = PIN_PC2;
    int echoPin = PIN_PC3;
    double duration;
    double distance;
    double avrDistance;
    void setup();
    double avrDist();
    double get_distance(); 
};