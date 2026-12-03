#include "IF_RFID.h"
#include "MFRC522.h"

/*
ATmega324PB = SS_PIN = 14, RST_PIN 17
ATmega2560 = SS_PIN = 53, RST_PIN 5
*/
IF_RFID::IF_RFID(byte SS_PIN_, byte RST_PIN_)
    : _ss(SS_PIN_), _rst(RST_PIN_) {}

void IF_RFID::begin() {
    delete _mfrc522;
    _mfrc522 = new MFRC522(_ss, _rst);
    SPI.begin();
    _mfrc522->PCD_Init();
}

String IF_RFID::readChip() {
    if (_mfrc522 == nullptr) {
        return "";   // begin() er ikke kaldt
    }

    if (!_mfrc522->PICC_IsNewCardPresent() || !_mfrc522->PICC_ReadCardSerial()) {
        return "";
    }

    String uidString = "";
    for (byte i = 0; i < _mfrc522->uid.size; i++) {
        if (_mfrc522->uid.uidByte[i] < 0x10) uidString += "0";
        uidString += String(_mfrc522->uid.uidByte[i], HEX);
    }
    uidString.toUpperCase();
    _mfrc522->PICC_HaltA();
    _mfrc522->PCD_StopCrypto1();

    return uidString;
}

byte IF_RFID::version() {
    return _mfrc522 ? _mfrc522->PCD_ReadRegister(MFRC522::VersionReg) : 0;
}