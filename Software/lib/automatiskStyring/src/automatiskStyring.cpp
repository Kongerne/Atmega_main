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
constexpr uint8_t NUM_JUNCTIONS = 7;   //Antal indkørsler til afkørslen
// Bit 0 = kryds 1, bit 1 = kryds 2, ... bit 6 = kryds 7
// 1 = kør ind, 0 = kør forbi. Eksempel: kryds 1, 3 og 5 = 0b0010101
uint8_t routeMask = 0b0010101;
uint8_t junctionIndex = 0;      // hvilket kryds er næste?

//Max distance for UL sensor to detect container
constexpr double MAX_CONTAINER_DISTANCE = 14.5; // cm

static bool inDriveway = false;     // er bilen i afkørslen?

static uint32_t ignoreLeftUntil = 0;    // ignorér venstre og kryds, indtil denne tid

//Constructor
automatiskStyring::automatiskStyring(state* s, IF_motorDrive* md, LDS* LDS, IF_ultralyd* UL, IF_GribeArm* arm) 
            : state_(s),  IF_motorDrive_(md), LDS_(LDS), UL_(UL), arm_(arm) {}

//Stop automatisk styring, stop motorer og tænd LED'er hvis spand tæt på
void automatiskStyring::stop() {
    IF_motorDrive_->stopMotors();
    double dist = UL_->get_distance();
    if(dist <= MAX_CONTAINER_DISTANCE && dist != 0.0)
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

//Automatisk styring: Følg linjen fremad, indtil spand er tæt på eller kryds skal drejes i
void automatiskStyring::followLine() {
    constexpr uint32_t UL_INTERVAL_MS  = 100;   // hvor ofte ultralydssensoren aflæses (Justerbar)
    static uint32_t lastUlTime  = 0;            //Tæller til sidste ultralydsaflæsning

    constexpr uint32_t CROSS_CONFIRM_MS = 30; // hvor længe kryds skal ses, før det behandles (Justerbar)
    static uint32_t crossStart = 0;     // hvornår begyndte 111 timer (111 = kryds)
    static bool crossHandled = false;   // er dette kryds behandlet?

    static uint32_t lostMainStart = 0;      // hvornår forsvandt tapen på hovedvejen?
    constexpr uint32_t LOST_MAIN_TIMEOUT_MS = 1500;   //Justerbar timeout for, hvor længe tapen skal være væk, før bilen stopper

    // Ultralyd: spand tæt på?
    if (millis() - lastUlTime >= UL_INTERVAL_MS) {  //Justerbar tjek. Minimum  UL_INTERVAL_MS ms mellem aflæsninger, for at undgå at spilde tid på at tjekke for ofte
        lastUlTime = millis();                      // opdater tidspunkt for sidste aflæsning
        const double dist = UL_->get_distance();    // aflæs afstand i cm
        if (dist <= MAX_CONTAINER_DISTANCE && dist != 0.0) {          // Spektrum UL sensor tjekker i.
            IF_motorDrive_->stopMotors();           // stop motorer
            *state_ = inDriveway ? AT_CONTAINER : STOPPED;  // skift til container-tilstand, hvis i afkørslen, ellers stop
            return;
        }
    }

    LDS_->update();                                 //Opdater linjesensorer og aflæs mønster
    const uint8_t p = LDS_->getPattern();           // aflæs mønster fra linjesensorer

    if (p != LDSPattern::LOST) {
        lostMainStart = 0;
    }

        //Tjek om venstre og kryds skal ignoreres, hvis bilen lige har forladt afkørslen
        if (millis() < ignoreLeftUntil &&
        (p == LDSPattern::LEFT || p == LDSPattern::HARD_LEFT || p == LDSPattern::CROSSROAD)) {
        IF_motorDrive_->driveStraight();
        return;
    }

    //Sætter krydsStart og krydsHåndteret til 0, hvis mønsteret ikke er kryds. Reset af kryds tjek.
    if (p != LDSPattern::CROSSROAD) {
        crossStart = 0;
        crossHandled = false;
    }

    //p er mønsteret fra linjesensorerne. LED'erne viser, hvad sensoren ser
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
            } else {
                // På hovedvejen fortsætter seneste motorkommando, men kun et stykke tid
                if (lostMainStart == 0) {
                    lostMainStart = millis();
                } else if (millis() - lostMainStart >= LOST_MAIN_TIMEOUT_MS) {
                    IF_motorDrive_->stopMotors();
                    lostMainStart = 0;
                    *state_ = STOPPED;
                }
            }
            break;

        case LDSPattern::CROSSROAD: 
            // TEST: vis, at den er ved et kryds
                digitalWrite(PIN_PC4, HIGH);
                digitalWrite(PIN_PC5, HIGH);
                digitalWrite(PIN_PC6, HIGH);

            //Hvis nyt kryds startes tæller
            if (crossStart == 0) {
                crossStart = millis();
            } // ellers er krydsStart allerede sat, og vi venter på at CROSS_CONFIRM_MS er gået
            else if (!crossHandled && millis() - crossStart >= CROSS_CONFIRM_MS) {
                crossHandled = true;            //Vi er sikre på, at det er et kryds, så vi håndterer det kun én gang
                // Hvis vi ikke er i afkørslen, tjek om vi skal dreje ind i afkørslen
                if (!inDriveway) {
                    const bool enter = (routeMask >> junctionIndex) & 1;  // tjek om vi skal dreje ind i afkørslen ved dette kryds
                    //Registrere kryds i routeMask og opdater junctionIndex til næste kryds
                    junctionIndex++;
                    if (junctionIndex >= NUM_JUNCTIONS) {
                        junctionIndex = 0;      // ny omgang
                    }
                    // Hvis vi skal dreje ind i afkørslen, skift til TURNING_LEFT_AT_JUNCTION-tilstand. 
                    //Afhænger af routeMask og junctionIndex, som bestemmer, om vi skal dreje ind i afkørslen eller ej
                    if (enter) {
                        *state_ = TURNING_LEFT_AT_JUNCTION;
                        return;
                    }
                }
            }
            IF_motorDrive_->driveStraight();
            break;
    }
}

//Følg linjen baglæns. Kør ud af afkørsel
void automatiskStyring::followLineBackwards() {
    LDS_->update();
    //kan godt være vi bare gør det her:
    IF_motorDrive_->driveStraightBack();
    delay(2500);
    IF_motorDrive_->turnRight();
    delay(1300);
    *state_ = TURNING_RIGHT_AT_JUNCTION;
}

void automatiskStyring::atContainer() {
    digitalWrite(PIN_PC4, HIGH);
    digitalWrite(PIN_PC5, HIGH);
    digitalWrite(PIN_PC6, HIGH);   // alle tændt = opsamling i gang

    // Kør arm til hjem-positioner, sæt container ned, grib container, løft container, ryst container, sæt container ned og slip container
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
    
    //Start kørsel baglæns ud af afkørslen
    *state_ = FOLLOWING_LINE_BACKWARDS;
}

void automatiskStyring::turnRightAtJunction() {
    //turn right at junction type shit
    IF_motorDrive_->turnRightAtJunction();
    LDS_->update();
    IF_motorDrive_->driveStraight(); //drive straight until line found
    if(LDS_->getPattern() == LDSPattern::HARD_RIGHT || LDS_->getPattern() == LDSPattern::RIGHT){
        inDriveway = false;
        ignoreLeftUntil = millis() + 1000;
        *state_ = FOLLOWING_LINE;
    }
}

void automatiskStyring::turnLeftAtJunction() {
    IF_motorDrive_->turnLeftAtJunction();
    delay(800);
    IF_motorDrive_->driveStraight();
    inDriveway = true;

    *state_ = FOLLOWING_LINE;
}