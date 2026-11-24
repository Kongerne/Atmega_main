#pragma once

#include <Arduino.h>

struct lineSensorState {
    bool lineDetectedLeft;   // True, når venstre sensor sender LOW.
    bool lineDetectedCenter; // True, når midterste sensor sender LOW.
    bool lineDetectedRight;  // True, når højre sensor sender LOW.
};

class LDS {
public:
    // Opretter en linjedetektor med pins for venstre, midterste og højre sensor.
    LDS(uint8_t leftPin, uint8_t centerPin, uint8_t rightPin);

    // Konfigurerer sensor-pins som input og laver den første aflæsning.
    void begin();

    // Aflæser alle tre sensorer og gemmer deres aktuelle status.
    void update();

    // Returnerer status for alle tre sensorer samlet, som bruges til overvågning og debugging.
    lineSensorState getSensorState() const;

    // Returnerer bitmønstre, som bruges til styrning af bilen. 
    uint8_t getPattern() const;

private:
    uint8_t leftPin;
    uint8_t centerPin;
    uint8_t rightPin;
    lineSensorState sensorState;
};