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

//Korrekt
// Beregner checksum som summen af alle bytes
uint8_t IF_arduino::calculateChecksum(uint8_t cmd, uint8_t len, const uint8_t* data) {
    uint8_t checksum = cmd + len;
    for (uint8_t i = 0; i < len; i++) {
        checksum += data[i];
    }
    return checksum;
}

uint16_t IF_arduino::calculateCrc16(
    uint8_t command, const uint8_t* data, uint8_t len) {
    uint16_t crc = 0xFFFF;
    const auto addByte = [&crc](uint8_t byte) {
        crc ^= static_cast<uint16_t>(byte) << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) != 0
                ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                : static_cast<uint16_t>(crc << 1);
        }
    };

    addByte(command);
    for (uint8_t i = 0; i < len; ++i) {
        addByte(data[i]);
    }
    return crc;
}

uint16_t IF_arduino::calculatePacketCrc(
    uint8_t system, uint8_t subCmd, const uint8_t* data, uint8_t len) {
    const uint8_t command = (system & 0xF0) | (subCmd & 0x0F);
    return calculateCrc16(command, data, len);
}

bool IF_arduino::validateCommandEnvelope(uint16_t& commandId) {
    if (rxLen != 4) {
        return false;
    }

    commandId = (static_cast<uint16_t>(rxData[0]) << 8) | rxData[1];
    const uint8_t command = rxSystem | rxSubCmd;
    const uint16_t expectedCrc = calculateCrc16(command, rxData, 2);
    const uint16_t receivedCrc =
        (static_cast<uint16_t>(rxData[2]) << 8) | rxData[3];
    return expectedCrc == receivedCrc;
}

void IF_arduino::sendCommandAck(uint16_t commandId, bool accepted) {
    const uint8_t ackData[] = {
        static_cast<uint8_t>(commandId >> 8),
        static_cast<uint8_t>(commandId & 0xFF),
        static_cast<uint8_t>(accepted)
    };
    const uint8_t command = static_cast<uint8_t>(SYS_SYSTEM | SUB_ACK);
    const uint16_t crc = calculateCrc16(command, ackData, sizeof(ackData));
    const uint8_t ackWithCrc[] = {
        ackData[0], ackData[1], ackData[2],
        static_cast<uint8_t>(crc >> 8),
        static_cast<uint8_t>(crc & 0xFF)
    };
    sendDataAtMega(SYS_SYSTEM, SUB_ACK, ackWithCrc, sizeof(ackWithCrc));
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

bool IF_arduino::parseAndValidate() {
    if (packetAvailable) {
        return false;
    }

    constexpr uint32_t INTER_BYTE_TIMEOUT_MS = 50;
    while (Serial.available() > 0) {
        const uint32_t now = millis();
        if (receiveState_ != ReceiveState::WaitingForStart &&
            now - lastReceiveByteAt_ > INTER_BYTE_TIMEOUT_MS) {
            resetReceiveState();
        }

        const uint8_t byte = static_cast<uint8_t>(Serial.read());
        lastReceiveByteAt_ = now;

        switch (receiveState_) {
        case ReceiveState::WaitingForStart:
            if (byte == START_BYTE) {
                receiveState_ = ReceiveState::Command;
            }
            break;
        case ReceiveState::Command:
            receiveCommand_ = byte;
            receiveState_ = ReceiveState::Length;
            break;
        case ReceiveState::Length:
            if (byte > MAX_DATA_LENGTH) {
                resetReceiveState();
                if (byte == START_BYTE) {
                    receiveState_ = ReceiveState::Command;
                }
                sendError(ERR_BAD_LENGTH);
                break;
            }
            receiveLength_ = byte;
            receiveIndex_ = 0;
            receiveState_ = receiveLength_ == 0
                ? ReceiveState::Checksum
                : ReceiveState::Payload;
            break;
        case ReceiveState::Payload:
            receivePayload_[receiveIndex_++] = byte;
            if (receiveIndex_ == receiveLength_) {
                receiveState_ = ReceiveState::Checksum;
            }
            break;
        case ReceiveState::Checksum:
            if (byte != calculateChecksum(
                    receiveCommand_, receiveLength_, receivePayload_)) {
                const uint8_t failedCommand = receiveCommand_;
                resetReceiveState();
                if (byte == START_BYTE) {
                    receiveState_ = ReceiveState::Command;
                }
                if ((failedCommand & 0xF0) != SYS_ERROR) {
                    sendError(ERR_CHECKSUM);
                }
                break;
            }

            rxSystem = receiveCommand_ & 0xF0;
            rxSubCmd = receiveCommand_ & 0x0F;
            rxLen = receiveLength_;
            for (uint8_t i = 0; i < receiveLength_; ++i) {
                rxData[i] = receivePayload_[i];
            }
            resetReceiveState();
            packetAvailable = true;
            return true;
        }
    }

    return false;
}

void IF_arduino::resetReceiveState() {
    receiveState_ = ReceiveState::WaitingForStart;
    receiveLength_ = 0;
    receiveIndex_ = 0;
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

