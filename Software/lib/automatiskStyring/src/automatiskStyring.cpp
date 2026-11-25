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
automatiskStyring::automatiskStyring(state* s, IF_motorDrive* md, LDS* LDS) 
            : state_(s),  IF_motorDrive_(md), LDS_(LDS) {}

void automatiskStyring::stop() {
    //do stopped type shit
    IF_motorDrive_->stopMotors();
}

void automatiskStyring::followLine() {
    //do follow line type shit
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
        //hvad skal der ske her?
        break;

        case LDSPattern::CROSSROAD:
        // hvad skal der ske her??
        break;
    }

}

void automatiskStyring::followLineBackwards() {
    //do follow line backwards stuff
}

void automatiskStyring::atContainer() {
    //do UC2, opsamler affaldsbeholder
}

void automatiskStyring::turnRightAtJunction() {
    //turn right at junction type shit
    IF_motorDrive_->turnRightAtJunction();
}

void automatiskStyring::turnLeftAtJunction() {
    //turn left at junction type shit
    IF_motorDrive_->turnLeftAtJunction();
}

