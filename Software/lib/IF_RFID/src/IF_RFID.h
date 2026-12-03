#pragma once

#include <Arduino.h>
#include "MFRC522.h"


class IF_RFID {
public:
    IF_RFID(byte ssPin, byte rstPin);
    void begin();
    String readChip();
    byte version();
private:
    byte _ss, _rst;
    MFRC522* _mfrc522 = nullptr;
};
