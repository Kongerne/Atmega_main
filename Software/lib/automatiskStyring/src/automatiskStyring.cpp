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

//ctor
automatiskStyring::automatiskStyring(state* s, IF_motorDrive* md, LDS* LDS, IF_ultralyd* UL) 
            : state_(s),  IF_motorDrive_(md), LDS_(LDS), UL_(UL) {}

void automatiskStyring::stop() {
    //do stopped type shit
    IF_motorDrive_->stopMotors();
    double dist = UL_->get_distance();
    if(dist <= 20 && dist != 0.0)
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
    static unsigned long lastSendTime = 0;
    static unsigned long ULIntervalMs = 200;

    unsigned long now = millis();
    if(now - lastSendTime >= ULIntervalMs){
        lastSendTime = now;
        double dist = UL_->get_distance();
        if(dist <= 20 && dist != 0.0){
            *state_ = STOPPED;
        }
    }

    static uint8_t oldPattern = 0;
    LDS_->update();
    switch (LDS_->getPattern())
    {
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
            IF_motorDrive_->stopMotors();
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, LOW);
            digitalWrite(PIN_PC6, LOW);

            //stand in code, indtil vi får kommunikation til rpi på plads
            delay(2000);
            *state_ = FOLLOWING_LINE_BACKWARDS;
            break;

        case LDSPattern::CROSSROAD:
        // hvad skal der ske her??
            digitalWrite(PIN_PC4, HIGH);
            digitalWrite(PIN_PC5, HIGH);
            digitalWrite(PIN_PC6, HIGH);
            if(oldPattern != LDSPattern::CROSSROAD){
                //send someting to rpi
                *state_ = TURNING_LEFT_AT_JUNCTION; //for testing before we have rpi communication
            }
        break;
    }
    oldPattern = LDS_->getPattern();

}

void automatiskStyring::followLineBackwards() {
    //kan godt være vi bare gør det her:
    IF_motorDrive_->driveStraightBack();
    delay(1800);
    IF_motorDrive_->turnRight();
    delay(1200);
    *state_ = TURNING_RIGHT_AT_JUNCTION;

    /* LDS_->update();
    switch (LDS_->getPattern())
    {
        case LDSPattern::STRAIGHT:
        IF_motorDrive_->driveStraightBack();
        digitalWrite(PIN_PC4, LOW);
        digitalWrite(PIN_PC5, HIGH);
        digitalWrite(PIN_PC6, LOW);
        break;

        case LDSPattern::LEFT:
        IF_motorDrive_->adjustLeftBack();
        digitalWrite(PIN_PC4, HIGH);
        digitalWrite(PIN_PC5, HIGH);
        digitalWrite(PIN_PC6, LOW);
        break;
        
        case LDSPattern::HARD_LEFT:
        IF_motorDrive_->turnLeftBack();
        digitalWrite(PIN_PC4, HIGH);
        digitalWrite(PIN_PC5, LOW);
        digitalWrite(PIN_PC6, LOW);
        break;

        case LDSPattern::RIGHT:
        IF_motorDrive_->adjustRightBack();
        digitalWrite(PIN_PC4, LOW);
        digitalWrite(PIN_PC5, HIGH);
        digitalWrite(PIN_PC6, HIGH);
        break;

        case LDSPattern::HARD_RIGHT:
        IF_motorDrive_->turnRightBack();
        digitalWrite(PIN_PC4, LOW);
        digitalWrite(PIN_PC5, LOW);
        digitalWrite(PIN_PC6, HIGH);
        break;

        case LDSPattern::LOST:
        //hvad skal der ske her?
        IF_motorDrive_->stopMotors();
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, LOW);
            digitalWrite(PIN_PC6, LOW);
            break;
        break;

        case LDSPattern::CROSSROAD:
        // hvad skal der ske her??
        break;
    } */
}

void automatiskStyring::atContainer() {
    //do UC2, opsamler affaldsbeholder
}

void automatiskStyring::turnRightAtJunction() {
    //turn right at junction type shit
    LDS_->update();
    IF_motorDrive_->driveStraight(); //drive straight until line found
    if(LDS_->getPattern() == LDSPattern::HARD_RIGHT){
        *state_ = FOLLOWING_LINE;
    }
}

void automatiskStyring::turnLeftAtJunction() {
    //turn left at junction type shit
    IF_motorDrive_->turnLeftAtJunction();
    delay(800);
    IF_motorDrive_->driveStraight();

    *state_ = FOLLOWING_LINE;
}



