#include "IF_Arduino.h"

// Initialiserer UART-kommunikation med den angivne baudrate
void IF_arduino::begin(unsigned long baud) { 
    Serial.begin(baud); 
    #ifdef IF_DEBUG
        Serial1.begin(9600);
    #endif
}

// Modtager data fra Pi og returnerer sand, hvis en gyldig pakke blev modtaget
bool IF_arduino::receiveDataAtMega() { return parseAndValidate(); }


/*
// Venter på svar fra ATmega. Returnerer sand, hvis en pakke med det ønskede system og subCmd modtages inden for timeout.
bool IF_arduino::waitForResponse(uint8_t system, uint8_t subCmd, unsigned long timeoutMs) {
    unsigned long start = millis();
    while (millis() - start < timeoutMs) {
        if (parseAndValidate()) {
            if (rxSystem == system && rxSubCmd == subCmd) return true;
            packetAvailable = false;   // anden pakke end forventet, kasseres
        }
    }
    return false;
}
    */


/*
// Sender en forespørgsel om at hente en samling fra ATmega
void IF_arduino::requestCollection(const uint8_t *data, uint8_t len) {
    sendDataAtMega(SYS_ARM, SUB_COLLECTION_REQUEST, data, len);
}
*/

void IF_arduino::sendError(uint8_t errorCode) {
    sendDataAtMega(SYS_ERROR, errorCode, nullptr, 0); 
}

//KORREKT
//Skrivning af bytes i byte.
void IF_arduino::writePhysicalByteAtMega(uint8_t byte) {
    Serial.write(byte);
}

//KORREKT
//Læsning af bytes. Sand hvis der bliver læst.
bool IF_arduino::readPhysicalByte(uint8_t &byte, unsigned long timeoutMs) {
    unsigned long startTime = millis();

    //vent på at der er data tilgængelig eller timeout udløber
    while(Serial.available() == 0) {
        if (millis() - startTime >= timeoutMs) {
            return false; // Timeout udløbet. Byte nåede ikke frem i tide.
        }
    }

    //Læs byte fra Serial buffer
    byte = Serial.read();
    return true;
}

//Korrekt
// Beregner checksum som summen af alle bytes
uint8_t IF_arduino::calculateChecksum(uint8_t cmd, uint8_t len, const uint8_t* data) {
    uint8_t checksum = cmd + len;
    for (uint8_t i = 0; i < len; i++) {
        checksum += data[i];
    }
    return checksum;
}


//Korrekt
// Faelles funktion til at samle og sende data via UART
void IF_arduino::sendDataAtMega(uint8_t system, uint8_t subCmd, const uint8_t* data, uint8_t len) {
    //Fejltjek
    if(data == nullptr && len > 0) {
        DBG("Invalid data pointer");
        return;
    }

    if(subCmd > 0x0F) {
        DBG("subCmd out of range");
        return;
    }

    if(len > MAX_DATA_LENGTH) {
    DBG("Data too long");
    return;
}
    //bitvist and Beholder kun de nederste 4 bit (0-15)
    //bitvis or til at systemId og subCmd sammen. systemId = øverste 4 bits subCmd = nederste 4 bit
    /*eksempel
    systemId = 0x20;   // 0010 0000
    subCmd   = 0x03;   // 0000 0011

    cmdField = 0x23;   // 0010 0011 
    bruges til at spare båndbredde.
    */
    uint8_t cmdField = (system & 0xF0) | (subCmd & 0x0F);

    //udregning af Checksum
    uint8_t checksumValue = calculateChecksum(cmdField, len, data);

    //Send vores statbyte, kommando ..
    writePhysicalByteAtMega(START_BYTE); //Startbyte definerer, at ny data er på vej
    writePhysicalByteAtMega(cmdField); //indikerer system og handling.
    writePhysicalByteAtMega(len); //antallet af databytes
    for (uint8_t i = 0; i < len; i++) {
       writePhysicalByteAtMega(data[i]);     //send data bits.
    }
    writePhysicalByteAtMega(checksumValue); //fejltjeksum. 
}

//KORREKT
bool IF_arduino::parseAndValidate() {
    if (packetAvailable) {
        return false;
    }


    uint8_t cmdField = 0;
    uint8_t len = 0;

    // Søg efter startbyten. Bytes der ikke er 0xAA kasseres, så vi
    // kommer i takt igen efter støj eller en afbrudt pakke.
    bool foundStart = false;
    while(Serial.available() > 0) {
        if(Serial.read() == START_BYTE) {
            foundStart = true;
            break;
        }
    }

    // Ingen startbyte i bufferen -> returner med det samme
    if(!foundStart) {
        return false;
    }

    // Læs CMD
    if(!readPhysicalByte(cmdField)) {
        DBG("Failed to read command field");
        sendError(ERR_TIMEOUT);
        return false;
    }

    // Læs længde
    if(!readPhysicalByte(len)) {
        DBG("Failed to read length");
        sendError(ERR_TIMEOUT);
        return false;
    }

    //Tjek, at længden ikke overstiger vores maksimale længde
    if(len > MAX_DATA_LENGTH) {
        DBG("Invalid packet length!");
        sendError(ERR_BAD_LENGTH);
        return false;
    }

    //Opsæt data opbevaring
    uint8_t data[MAX_DATA_LENGTH];

    // Læs databytes
    for(uint8_t i = 0; i < len; i++) {
        if(!readPhysicalByte(data[i]))
        {
            DBG("Failed to read payload");
            sendError(ERR_TIMEOUT);
            return false;
        }
    }

    //Til læsning af modtaget checksum
    uint8_t receivedChecksum;

    // Læs checksum
    if(!readPhysicalByte(receivedChecksum)) {
        DBG("Failed to read checksum");
        sendError(ERR_TIMEOUT);
        return false;
    }

    // Beregn checksum variable
    uint8_t calculatedChecksum = calculateChecksum(cmdField, len, data);

    //Beregning af checksum. Skal være lig med modtaget checksum ellers fejl.
    if(receivedChecksum != calculatedChecksum) {
        DBG("Checksum error!");
        // Svar ikke på fejlpakker, ellers kan to enheder blive ved med at sende fejl til hinanden
        if((cmdField & 0xF0) != SYS_ERROR) {
            sendError(ERR_CHECKSUM);
        }
        return false;
    }

    // Gem pakken, så loop() kan hente den
    rxSystem = cmdField & 0xF0;
    rxSubCmd = cmdField & 0x0F;
    rxLen = len;
    for(uint8_t i = 0; i < len; i++) {
        rxData[i] = data[i];
    }

    DBG("Packet processed successfully");
    packetAvailable = true;

    return true;
}

/*
ULStatus IF_arduino::requestULStatus() {
    ULStatus result = { false, 0 };

    packetAvailable = false;   // kasser gammel pakke
    sendDataAtMega(SYS_SENSOR, SUB_UL_REQUEST, nullptr, 0);

    if (waitForResponse(SYS_SENSOR, SUB_UL_RESPONSE, RESPONSE_TIMEOUT_MS) && rxLen >= 2) {
        result.distanceCm = ((uint16_t)rxData[0] << 8) | rxData[1];
        result.valid = true;
    }
    packetAvailable = false;
    return result;
}

bool IF_arduino::requestAtJunction() {
    packetAvailable = false;
    sendDataAtMega(SYS_SENSOR, SUB_JUNCTION_REQUEST, nullptr, 0);

    bool atJunction = false;
    if (waitForResponse(SYS_SENSOR, SUB_JUNCTION_RESPONSE, RESPONSE_TIMEOUT_MS) && rxLen >= 1) {
        atJunction = (rxData[0] != 0);
    }
    packetAvailable = false;
    return atJunction;   // false ved timeout
}


CollectionStatus IF_arduino::receiveStatus() {
    if (!packetAvailable) {
        receiveDataAtMega();
    }

    if (packetAvailable && rxSystem == SYS_SYSTEM && rxSubCmd == SUB_STATUS && rxLen >= 1) {
        CollectionStatus status = static_cast<CollectionStatus>(rxData[0]);
        packetAvailable = false;   // pakken er brugt
        return status;
    }
    return CollectionStatus::UNKNOWN;
}


void IF_arduino::sendCommand(const arduinoCommand &cmd) {
    sendDataAtMega(cmd.system, cmd.subCmd, cmd.data, cmd.len);
}

//KORREKT
void IF_arduino::requestPickUp(const uint8_t *data, uint8_t len) {

    sendDataAtMega(SYS_GRIPPER, SUB_PICKUP_REQUEST, data, len);
}

//KORREKT
void IF_arduino::requestRFIDChip(const uint8_t *data, uint8_t len) {
    sendDataAtMega(SYS_RFID, SUB_RFID_REQUEST, data, len);
}
*/


// Afstand fra ultralyd. MSB først, så Pi'en kan samle den igen.
void IF_arduino::sendData(uint16_t distanceCm, uint8_t IR_status, const char* RFID_uid) {
    uint8_t d[MAX_DATA_LENGTH]{};
    d[0] = distanceCm >> 8;
    d[1] = distanceCm & 0xFF;
    d[2] = IR_status;

    uint8_t uidBytes = 0;
    if (RFID_uid != nullptr) {
        const auto hexNibble = [](char value) -> int {
            if (value >= '0' && value <= '9') return value - '0';
            if (value >= 'A' && value <= 'F') return value - 'A' + 10;
            if (value >= 'a' && value <= 'f') return value - 'a' + 10;
            return -1;
        };

        uint8_t charIndex = 0;
        while (RFID_uid[charIndex] != '\0') {
            if (charIndex >= 26 || RFID_uid[charIndex + 1] == '\0' ||
                uidBytes >= MAX_DATA_LENGTH - 3) {
                DBG("Invalid RFID UID length");
                uidBytes = 0;
                break;
            }

            const int high = hexNibble(RFID_uid[charIndex]);
            const int low = hexNibble(RFID_uid[charIndex + 1]);
            if (high < 0 || low < 0) {
                DBG("Invalid RFID UID");
                uidBytes = 0;
                break;
            }

            d[3 + uidBytes] = static_cast<uint8_t>((high << 4) | low);
            ++uidBytes;
            charIndex += 2;
        }
    }

    sendDataAtMega(SYS_SENSOR, SUB_DATA, d, 3 + uidBytes);
}


void IF_arduino::sendJunction(bool atJunction) {
    uint8_t d = atJunction ? 1 : 0;
    sendDataAtMega(SYS_SENSOR, SUB_JUNCTION, &d, 1);
}


void IF_arduino::sendRFIDUid(const uint8_t* uid, uint8_t len) {
    sendDataAtMega(SYS_STATE, SUB_PICKUP_REQUEST , uid, len);
}


void IF_arduino::sendStatus(CollectionStatus status) {
    uint8_t d = static_cast<uint8_t>(status);
    sendDataAtMega(SYS_SYSTEM, SUB_STATUS, &d, 1);
}

