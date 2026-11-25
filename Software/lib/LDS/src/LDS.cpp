#include "LDS.hpp"


namespace LDSPattern
{
    constexpr uint8_t HARD_LEFT  = 0b100;
    constexpr uint8_t LEFT       = 0b110;
    constexpr uint8_t STRAIGHT   = 0b010;
    constexpr uint8_t RIGHT      = 0b011;
    constexpr uint8_t HARD_RIGHT = 0b001;
    constexpr uint8_t LOST       = 0b000;
    constexpr uint8_t CROSSROAD  = 0b111;
}


// Gemmer pin-numrene og starter sensorstatus som inaktiv.
LDS::LDS(uint8_t leftPin, uint8_t centerPin, uint8_t rightPin)
    : leftPin(leftPin),
      centerPin(centerPin),
      rightPin(rightPin),
      sensorState{false, false, false} {}


// Gør sensor-pins klar som digitale input og opdaterer status med det samme.
void LDS::begin() {
    pinMode(leftPin, INPUT);
    pinMode(centerPin, INPUT);
    pinMode(rightPin, INPUT);
    update();
    pinMode(PIN_PC4, OUTPUT);
    pinMode(PIN_PC5, OUTPUT);
    pinMode(PIN_PC6, OUTPUT);
}

// Læser hver sensor én gang. LOW betyder, at linjen er detekteret, og HIGH betyder, at linjen ikke er detekteret.
void LDS::update() {
    sensorState.lineDetectedLeft = digitalRead(leftPin) == LOW;
    sensorState.lineDetectedCenter = digitalRead(centerPin) == LOW;
    sensorState.lineDetectedRight = digitalRead(rightPin) == LOW;
}

// Returnerer en kopi af den senest gemte status for alle sensorer.
// Denne funktion bruges primært til debugging og til at give main-programmet adgang til sensorstatus uden at ændre den.
// Funktionen sendes til brugerinterfacet
lineSensorState LDS::getSensorState() const {
    return sensorState;
}

/* Denne funktion returnere sensorernes tilstand som et bitmønster
Bit 2 = venstre sensor 
Bit 1 = Center sensor
Bit 0 = Højre sensor

Eks.
0b010 = center sensor ser linjen
0b011 = center og højre sensor ser linjen */

uint8_t LDS::getPattern() const {
    return (sensorState.lineDetectedLeft << 2) |
           (sensorState.lineDetectedCenter << 1) |
           (sensorState.lineDetectedRight);
}