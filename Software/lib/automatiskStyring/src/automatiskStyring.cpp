#include <Arduino.h>
#include "automatiskStyring.h"
#include "LDS.hpp"
#include "..\..\IF_Motorstyring_hjul\src\IF_motorDriver.h"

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

// Kan sættes af anden kode, før bilen når en afkørsel
bool turnAtNextJunction = true;     // true til test
static bool inDriveway = false;     // er bilen i afkørslen?
bool containerDone = false; 

//ctor
automatiskStyring::automatiskStyring(state* s, IF_motorDrive* md, LDS* LDS, IF_ultralyd* UL, IF_GribeArm* arm) 
            : state_(s),  IF_motorDrive_(md), LDS_(LDS), UL_(UL), arm_(arm) {}

void automatiskStyring::stop() {
    IF_motorDrive_->stopMotors();
    double dist = UL_->get_distance();
    if(dist <= 17 && dist != 0.0)
    {
        digitalWrite(PIN_PC4, HIGH);
        digitalWrite(PIN_PC5, HIGH);
        digitalWrite(PIN_PC6, HIGH);
    }
    else 
    {
        digitalWrite(PIN_PC4, LOW);
        digitalWrite(PIN_PC5, LOW);
        digitalWrite(PIN_PC6, LOW);
    }
    
}

void automatiskStyring::followLine() {
    constexpr uint32_t UL_INTERVAL_MS  = 200;
    static uint32_t lastUlTime  = 0;

    constexpr uint32_t CROSS_CONFIRM_MS = 10; // skal tunes
    static uint32_t crossStart = 0;     // hvornår begyndte 111?
    static bool crossHandled = false;   // er dette kryds behandlet?

    // Ultralyd: spand tæt på?
    if (millis() - lastUlTime >= UL_INTERVAL_MS) {
        lastUlTime = millis();
        const double dist = UL_->get_distance();
        if (dist <= 15 && dist != 0.0) {
            IF_motorDrive_->stopMotors();
            *state_ = inDriveway ? AT_CONTAINER : STOPPED;
            return;
        }
    }

    LDS_->update();
    const uint8_t p = LDS_->getPattern();

    if (p != LDSPattern::CROSSROAD) {
        crossStart = 0;
        crossHandled = false;
    }

    switch (p){
        case LDSPattern::STRAIGHT:
            IF_motorDrive_->driveStraight();
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, HIGH);
            digitalWrite(PIN_PC6, LOW);
            break;

        case LDSPattern::LEFT:
            IF_motorDrive_->adjustLeft();
            digitalWrite(PIN_PC4, HIGH);
            digitalWrite(PIN_PC5, HIGH);
            digitalWrite(PIN_PC6, LOW);
            break;

        case LDSPattern::HARD_LEFT:
            IF_motorDrive_->turnLeft();
            digitalWrite(PIN_PC4, HIGH);
            digitalWrite(PIN_PC5, LOW);
            digitalWrite(PIN_PC6, LOW);
            break;

        case LDSPattern::RIGHT:
            IF_motorDrive_->adjustRight();
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, HIGH);
            digitalWrite(PIN_PC6, HIGH);
            break;

        case LDSPattern::HARD_RIGHT:
            IF_motorDrive_->turnRight();
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, LOW);
            digitalWrite(PIN_PC6, HIGH);
            break;

        case LDSPattern::LOST:
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, LOW);
            digitalWrite(PIN_PC6, LOW);
            if (inDriveway) {
                IF_motorDrive_->stopMotors();
                delay(2000);
                *state_ = FOLLOWING_LINE_BACKWARDS;
            }
            // ellers fortsætter seneste motorkommando
            break;

        case LDSPattern::CROSSROAD: 
            // TEST: vis, at den er ved et kryds
                digitalWrite(PIN_PC4, HIGH);
                digitalWrite(PIN_PC5, HIGH);
                digitalWrite(PIN_PC6, HIGH);

            if (crossStart == 0) {
                crossStart = millis();
            } 
            else if (!crossHandled && millis() - crossStart >= CROSS_CONFIRM_MS) {
                crossHandled = true;
                
                if (turnAtNextJunction && !inDriveway) {
                    turnAtNextJunction = false;
                    *state_ = TURNING_LEFT_AT_JUNCTION;
                    return;
                }
            }
            IF_motorDrive_->driveStraight();
            break;

        }
}

void automatiskStyring::followLineBackwards() {
    constexpr uint32_t LOST_TIMEOUT_MS = 1500;  // sikkerhedsstop

    static bool tapeSeen = false;    // har vi fundet tapen?
    static uint32_t lostStart = 0;   // hvornår forsvandt tapen?

    LDS_->update();

    const uint8_t p = LDS_->getPattern();

    // LED'erne viser, hvad sensoren ser
    digitalWrite(PIN_PC4, (p & 0b100) ? HIGH : LOW);
    digitalWrite(PIN_PC5, (p & 0b010) ? HIGH : LOW);
    digitalWrite(PIN_PC6, (p & 0b001) ? HIGH : LOW);

    if (p != LDSPattern::LOST) {
        tapeSeen = true;
        lostStart = 0;
    }

    switch (p) {
        case LDSPattern::STRAIGHT:   IF_motorDrive_->driveStraightBack(); break;
        case LDSPattern::LEFT:       IF_motorDrive_->adjustLeftBack();    break;
        case LDSPattern::HARD_LEFT:  IF_motorDrive_->turnLeftBack();      break;
        case LDSPattern::RIGHT:      IF_motorDrive_->adjustRightBack();   break;
        case LDSPattern::HARD_RIGHT: IF_motorDrive_->turnRightBack();     break;

        case LDSPattern::LOST:
            if (!tapeSeen) {
                IF_motorDrive_->driveStraightBack();    // bak hen til tapen
            }
            // ellers fortsætter seneste bakkommando

            if (lostStart == 0) {
                lostStart = millis();
            } else if (millis() - lostStart >= LOST_TIMEOUT_MS) {
                IF_motorDrive_->stopMotors();
                tapeSeen = false;
                lostStart = 0;
                *state_ = STOPPED;
            }
            break;

            case LDSPattern::CROSSROAD:     // ude af afkørslen
            delay(500);                 // skal tunes - Tid den drejer på stedet, før den kører fremad
            IF_motorDrive_->stopMotors();
            tapeSeen = false;
            lostStart = 0;
            *state_ = TURNING_RIGHT_AT_JUNCTION;
            break;
    }
}

void automatiskStyring::atContainer() {

    // Alle LED'er blinker, mens den venter
    const uint8_t led = ((millis() / 250) % 2) ? HIGH : LOW;
    digitalWrite(PIN_PC4, led);
    digitalWrite(PIN_PC5, led);
    digitalWrite(PIN_PC6, led);

    arm_->home_K(230);
    arm_->home_M(80);
    delay(2000);
    arm_->putDownContainer();
    delay(2000);
    arm_->gripContainer();
    delay(1000);
    arm_->liftContainer(150);
    delay(2000);
    arm_->shakeContainer();
    delay(2000);
    arm_->putDownContainer();
    delay(2000);
    arm_->releaseContainer(230);
    delay(2000);
    arm_->home_M(80);
    
    *state_ = FOLLOWING_LINE_BACKWARDS;

}

void automatiskStyring::turnRightAtJunction() {
    IF_motorDrive_->turnRightAtJunction();
    delay(500);                 // skal tunes - Tid den drejer på stedet, før den kører fremad

    do {
        LDS_->update();
    } while (LDS_->getPattern() != LDSPattern::STRAIGHT);

    IF_motorDrive_->driveStraight();
    delay(500);                 // kom væk fra krydset, skal tunes
    inDriveway = false;
    
    *state_ = FOLLOWING_LINE;
} 

void automatiskStyring::turnLeftAtJunction() {
    IF_motorDrive_->turnLeftAtJunction();
    delay(800);
    IF_motorDrive_->driveStraight();
    inDriveway = true;

    *state_ = FOLLOWING_LINE;
}