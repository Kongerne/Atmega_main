#include <Arduino.h>
#include <stdlib.h>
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
constexpr uint8_t NUM_JUNCTIONS = 5;   //Antal indkørsler til afkørslen
// Bit 0 = kryds 1, bit 1 = kryds 2, ... bit 6 = kryds 7
// 1 = kør ind, 0 = kør forbi. Eksempel: kryds 1, 3 og 5 = 0b0010101
uint8_t routeMask = 0b00000;
uint8_t junctionIndex = 0;      // hvilket kryds er næste?

int UARTBLOCK = 500;


//Max distance for UL sensor to detect container
constexpr double MAX_CONTAINER_DISTANCE = 16.5; // cm

static uint32_t ignoreLeftUntil = 0;    // ignorér venstre og kryds, indtil denne tid
static uint32_t lastJunctionAt = 0;

//LED TIL BAK
static void setLeds(bool l, bool m, bool r) {
    digitalWrite(PIN_PC4, l ? HIGH : LOW);
    digitalWrite(PIN_PC5, m ? HIGH : LOW);
    digitalWrite(PIN_PC6, r ? HIGH : LOW);
}

//Constructor
automatiskStyring::automatiskStyring(state* s, IF_motorDrive* md, LDS* LDS, IF_ultralyd* UL, IF_GribeArm* arm, IF_RFID* RFID, IF_arduino* pi) 
            : state_(s),  IF_motorDrive_(md), LDS_(LDS), UL_(UL), arm_(arm), RFID_(RFID), pi_(pi) {}

//Stop automatisk styring, stop motorer og tænd LED'er hvis spand tæt på
void automatiskStyring::stop() {
    junctionWaiting_ = false;
    junctionResponseReceived_ = false;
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

    constexpr uint32_t JUNCTION_LOCKOUT_MS = 2000;   // skal tunes
    constexpr uint32_t CROSS_CONFIRM_MS = 100; // hvor længe kryds skal ses, før det behandles (Justerbar)
    static uint32_t crossStart = 0;     // hvornår begyndte 111 timer (111 = kryds)
    static bool crossHandled = false;   // er dette kryds behandlet?
    static uint8_t junctionRequestId = 0;

    static uint32_t lostMainStart = 0;      // hvornår forsvandt tapen på hovedvejen?
    constexpr uint32_t LOST_MAIN_TIMEOUT_MS = 1500;   //Justerbar timeout for, hvor længe tapen skal være væk, før bilen stopper

    if (junctionWaiting_) {
        IF_motorDrive_->stopMotors();
        if (!junctionResponseReceived_) {
            return;
        }

        junctionWaiting_ = false;
        junctionResponseReceived_ = false;
        if (junctionEnter_) {
            *state_ = TURNING_LEFT_AT_JUNCTION;
            return;
        }
    }

    // Ultralyd: spand tæt på?
    if (millis() - lastUlTime >= UL_INTERVAL_MS) {  //Justerbar tjek. Minimum  UL_INTERVAL_MS ms mellem aflæsninger, for at undgå at spilde tid på at tjekke for ofte
        lastUlTime = millis();                      // opdater tidspunkt for sidste aflæsning
        const double dist = UL_->get_distance();    // aflæs afstand i cm
        if (dist <= MAX_CONTAINER_DISTANCE && dist != 0.0) {          // Spektrum UL sensor tjekker i.
            IF_motorDrive_->stopMotors();           // stop motorer
            *state_ = AT_CONTAINER;  // skift til container-tilstand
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
            IF_motorDrive_->();
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, LOW);
            digitalWrite(PIN_PC6, HIGH);
            break;

        case LDSPattern::LOST:
            digitalWrite(PIN_PC4, LOW);
            digitalWrite(PIN_PC5, LOW);
            digitalWrite(PIN_PC6, LOW);

            IF_motorDrive_->driveStraight(); // fortsæt ligeud, indtil tapen er fundet igen

            if (lostMainStart == 0) {
                lostMainStart = millis();
            } else if (millis() - lostMainStart >= LOST_MAIN_TIMEOUT_MS) {
                IF_motorDrive_->stopMotors();
                lostMainStart = 0;
                *state_ = STOPPED;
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

                if (lastJunctionAt != 0 && millis() - lastJunctionAt < JUNCTION_LOCKOUT_MS) {
                    IF_motorDrive_->driveStraight();
                    break;
                }

                const uint8_t requestId = junctionRequestId++;
                const uint8_t requestData[] = {requestId};
                bool enter = false;
                bool responseReceived = false;

                IF_motorDrive_->stopMotors();
                for (uint8_t attempt = 0; attempt < 3 && !responseReceived; ++attempt) {
                    pi_->sendDataAtMega(
                        SYS_STATE, SUB_JUNCTION_REQUEST, requestData, sizeof(requestData));
                    const uint32_t responseStart = millis();

                    while (millis() - responseStart < static_cast<uint32_t>(UARTBLOCK)) {
                        if (pi_->receiveDataAtMega()) {
                            const int rxSystem = pi_->getRxSystem();
                            const int rxSubCmd = pi_->getRxSubCmd();

                            if (rxSystem == SYS_STATE && rxSubCmd == SUB_ROUTE_FINISHED &&
                                pi_->getRxLen() >= 1 && pi_->getRxData()[0] == requestId) {
                                const uint8_t responseLength = pi_->getRxLen();
                                const uint8_t* response = pi_->getRxData();
                                const bool validLegacyResponse = responseLength == 1;
                                const bool validExtendedResponse =
                                    responseLength == 3 &&
                                    pi_->calculatePacketCrc(
                                        SYS_STATE, SUB_ROUTE_FINISHED, response, 1) ==
                                        ((static_cast<uint16_t>(response[1]) << 8) |
                                         response[2]);
                                if (validLegacyResponse || validExtendedResponse) {
                                    pi_->clearPacket();
                                    IF_motorDrive_->stopMotors();
                                    *state_ = STOPPED;
                                    return;
                                }
                            }

                            if (rxSystem == SYS_STATE && rxSubCmd == SUB_JUNCTION_RESPONSE &&
                                pi_->getRxLen() >= 2 && pi_->getRxData()[0] == requestId) {
                                const uint8_t responseLength = pi_->getRxLen();
                                const uint8_t* response = pi_->getRxData();
                                const bool validLegacyResponse = responseLength == 2;
                                const bool validExtendedResponse =
                                    responseLength == 4 &&
                                    pi_->calculatePacketCrc(
                                        SYS_STATE, SUB_JUNCTION_RESPONSE, response, 2) ==
                                        ((static_cast<uint16_t>(response[2]) << 8) |
                                         response[3]);
                                if (validLegacyResponse || validExtendedResponse) {
                                    enter = response[1] != 0;
                                    responseReceived = true;
                                }
                            }
                            pi_->clearPacket();
                            if (responseReceived) {
                                break;
                            }
                        }
                        delay(2);
                    }
                }

                lastJunctionAt = millis();

                if (!responseReceived) {
                    DBG("Junction response timeout after retries");
                    IF_motorDrive_->stopMotors();
                    *state_ = STOPPED;
                    return;
                }

                // Hvis vi skal dreje ind i afkørslen, skift til TURNING_LEFT_AT_JUNCTION-tilstand. 
                //Afhænger af routeMask og junctionIndex, som bestemmer, om vi skal dreje ind i afkørslen eller ej
                if (enter) {
                    *state_ = TURNING_LEFT_AT_JUNCTION;
                    return;
                }
            }
            IF_motorDrive_->driveStraight();
            break;
    }
}

void automatiskStyring::handleJunctionResponse(bool enter) {
    if (!junctionWaiting_) {
        return;
    }

    junctionEnter_ = enter;
    junctionResponseReceived_ = true;
}

//Følg linjen baglæns. Kør ud af afkørsel
void automatiskStyring::followLineBackwards() {
    constexpr uint32_t MAX_BACK_MS   = 30000;   // sikkerhedsstop
    constexpr uint32_t EXTRA_BACK_MS = 300;    // skal tunes: bak lidt forbi krydset
    constexpr uint32_t TURN_MS       = 1300;   // skal tunes: samme bue som før
    constexpr uint32_t BLINK_MS      = 200;    // blinktakt under bakning

    IF_motorDrive_->driveStraightBack();
    IF_motorDrive_->setSpeedLeft(50);  //Justerbar hastighed under bakning
    IF_motorDrive_->setSpeedRight(50); //Justerbar hastighed under bak
    IF_motorDrive_->driveStraightBack();
    
    delay(5000); // vent lidt, før vi starter bakning, for at sikre, at bilen er stabil*/
    IF_motorDrive_->setSpeedLeft(100);  //Justerbar hastighed under bakning
    IF_motorDrive_->setSpeedRight(100); //Justerbar hastighed under bak
    IF_motorDrive_->driveStraightBack(); // start bakning

    const uint32_t start = millis();
    uint8_t crossCount = 0;
    bool found = false;

    while (millis() - start < MAX_BACK_MS) {
        // Alle tre LED'er blinker, mens bilen bakker
        const bool on = ((millis() - start) / BLINK_MS) % 2 == 0;
        setLeds(on, on, on);

        LDS_->update();
        if (LDS_->getPattern() == LDSPattern::CROSSROAD) {
            if (++crossCount >= 2) { found = true; break; }   // to aflæsninger i træk
        } else {
            crossCount = 0;
        }
    }

    if (!found) {
        IF_motorDrive_->stopMotors();
        setLeds(true, false, true);        // fejl: kun de to yderste lyser
        *state_ = STOPPED;
        return;
    }

    setLeds(true, true, true);              //Kryds alle led lyser
    delay(EXTRA_BACK_MS);                  // bilen bakker stadig

    setLeds(false, false, false);          // slukket under drejet
    IF_motorDrive_->turnLeftBack();
    delay(500);
    IF_motorDrive_->stopMotors();
    delay(500);                            // vent lidt, så bilen er stabil efter drejet
    IF_motorDrive_->turnRight();
    delay(TURN_MS);
    IF_motorDrive_->stopMotors();
    *state_ = TURNING_RIGHT_AT_JUNCTION;
}

void automatiskStyring::atContainer() {
    digitalWrite(PIN_PC4, HIGH);
    digitalWrite(PIN_PC5, HIGH);
    digitalWrite(PIN_PC6, HIGH);   // alle tændt = opsamling i gang

    // Kør arm til hjem-positioner, sæt container ned, grib container, løft container, ryst container, sæt container ned og slip container
    arm_->home_K(230);
    arm_->home_M(80);
    delay(500);
    arm_->putDownContainer();
    delay(500);
    IF_motorDrive_->driveStraightSlow();
    delay(350);
    IF_motorDrive_->stopMotors();   ///BRAKE HER
    delay(500);
    arm_->gripContainer();
    delay(2000);
    //RFID tjek

    for(int i = 0; i < 10; i++) {
        String chipID = RFID_->readChip();
        if (chipID != "") {

            const uint8_t charCount = static_cast<uint8_t>(chipID.length());
            if (charCount == 0 || charCount % 2 != 0 ||
                charCount / 2 > IF_MAX_DATA_LENGTH - 4) {
                continue;
            }

            uint8_t uidBytes[IF_MAX_DATA_LENGTH];
            const uint8_t uidLength = charCount / 2;

            for (uint8_t byteIndex = 0; byteIndex < uidLength; ++byteIndex) {
                char hexPair[3] = {
                    chipID[2 * byteIndex],
                    chipID[2 * byteIndex + 1],
                    '\0'
                };
                uidBytes[byteIndex] = static_cast<uint8_t>(strtoul(hexPair, nullptr, 16));
            }

            static uint16_t nextRequestId = 0;
            const uint16_t requestId = nextRequestId++;
            uint8_t requestData[IF_MAX_DATA_LENGTH];
            requestData[0] = static_cast<uint8_t>(requestId >> 8);
            requestData[1] = static_cast<uint8_t>(requestId & 0xFF);
            for (uint8_t i = 0; i < uidLength; ++i) {
                requestData[i + 2] = uidBytes[i];
            }
            const uint16_t requestCrc = pi_->calculatePacketCrc(
                SYS_STATE, SUB_PICKUP_REQUEST, requestData, uidLength + 2);
            requestData[uidLength + 2] = static_cast<uint8_t>(requestCrc >> 8);
            requestData[uidLength + 3] = static_cast<uint8_t>(requestCrc & 0xFF);

            bool enter = false;
            bool responseReceived = false;

            for (uint8_t attempt = 0; attempt < 6 && !responseReceived; ++attempt) {
                const bool legacyRequest = attempt >= 3;
                if (legacyRequest) {
                    pi_->sendDataAtMega(
                        SYS_STATE, SUB_PICKUP_REQUEST, uidBytes, uidLength);
                } else {
                    pi_->sendDataAtMega(
                        SYS_STATE, SUB_PICKUP_REQUEST,
                        requestData, uidLength + 4);
                }
                const uint32_t responseStart = millis();

                while (millis() - responseStart < static_cast<uint32_t>(UARTBLOCK)) {
                    if (pi_->receiveDataAtMega()) {
                        int rxSystem = pi_->getRxSystem();
                        int rxSubCmd = pi_->getRxSubCmd();

                        if (rxSystem == SYS_STATE && rxSubCmd == SUB_RFID_RESPONSE) {
                            const uint8_t responseLength = pi_->getRxLen();
                            const uint8_t* response = pi_->getRxData();
                            if (responseLength == 5 &&
                                response[0] == static_cast<uint8_t>(requestId >> 8) &&
                                response[1] == static_cast<uint8_t>(requestId & 0xFF)) {
                                const uint16_t expectedCrc = pi_->calculatePacketCrc(
                                    SYS_STATE, SUB_RFID_RESPONSE, response, 3);
                                const uint16_t receivedCrc =
                                    (static_cast<uint16_t>(response[3]) << 8) | response[4];
                                if (expectedCrc == receivedCrc) {
                                    enter = response[2] != 0;
                                    responseReceived = true;
                                }
                            } else if (responseLength == 1 && legacyRequest) {
                                enter = response[0] != 0;
                                responseReceived = true;
                            } else if (responseLength == 1) {
                                attempt = 2;
                                pi_->clearPacket();
                                break;
                            }
                        }
                        pi_->clearPacket();

                        if (responseReceived) {
                            break;
                        }
                    }
                    delay(2);
                }
            }

            if (!responseReceived) {
                DBG("RFID response timeout after retries");
            }

            if(enter){
                arm_->liftContainer(150);
                delay(1000);
                arm_->shakeContainer();
                delay(1000);
                arm_->putDownContainer();
                delay(1000);
                break;
            }
        }
        delay(100);
    }

    
    arm_->releaseContainer(230);
    delay(1000);
    arm_->home_M(80);
    
    //Start kørsel baglæns ud af afkørslen
    *state_ = FOLLOWING_LINE_BACKWARDS;
}

void automatiskStyring::turnRightAtJunction() {
    constexpr uint32_t MAX_SEARCH_MS = 3000;   // sikkerhedsstop

    IF_motorDrive_->driveStraight();

    const uint32_t start = millis();
    bool found = false;
    while (millis() - start < MAX_SEARCH_MS) {
        LDS_->update();
        const uint8_t p = LDS_->getPattern();
        if (p != LDSPattern::LOST && p != LDSPattern::CROSSROAD) {
            found = true;
            break;
        }
    }

    if (!found) {
        IF_motorDrive_->stopMotors();
        *state_ = STOPPED;
        return; 
    }

    lastJunctionAt = millis();

    ignoreLeftUntil = millis() + 1000;
    *state_ = FOLLOWING_LINE;
}

void automatiskStyring::turnLeftAtJunction() {
    IF_motorDrive_->turnLeftAtJunction();
    delay(900);
    IF_motorDrive_->driveStraight();

    *state_ = FOLLOWING_LINE;
}