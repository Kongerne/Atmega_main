#ifndef IF_ARDUINO_H
#define IF_ARDUINO_H

#include <stdint.h>
#include <Arduino.h>


// Debugging macro i stedet for serial.println, så vi kan slå debug output til og fra med en compiler flag i stedet for, 
//at vi skal ændre i koden. Dette gør det nemmere at slå debug output til og fra uden at ændre i koden. - Evt. error tekst kan blokere.

#ifdef IF_DEBUG
  #define DBG(msg) Serial1.println(msg)
#else
  #define DBG(msg)
#endif

static const uint8_t START_BYTE = 0xAA;   // bruges i send og receive
constexpr uint8_t IF_MAX_DATA_LENGTH = 16; // Maksimal længde af data i en pakke. Bruges til at beskytte mod buffer overflow.

/*
struct ULStatus { bool valid; uint16_t distanceCm; };

struct arduinoCommand {
    uint8_t system;
    uint8_t subCmd;
    uint8_t len;
    uint8_t data[IF_MAX_DATA_LENGTH];
};
*/

// Enum for system IDs
enum SystemId : uint8_t {
    SYS_ERROR   = 0x00,
    SYS_STATE  = 0x10,
    SYS_SENSOR  = 0x20,
    SYS_SYSTEM  = 0x30,
    SYS_MANUEL_DRIVE  = 0x40,
    SYS_MANUEL_ARM    = 0x50,

//  SYS_DRIVE   = 0x10,
//  SYS_ARM     = 0x20,
//  SYS_GRIPPER = 0x30,
//  SYS_RFID    = 0x60
};

enum ErrorCode : uint8_t {
    ERR_BAD_START  = 0x01,
    ERR_BAD_LENGTH = 0x02,
    ERR_CHECKSUM   = 0x03,
    ERR_UNKNOWN_ID = 0x04,
    ERR_TIMEOUT    = 0x05
};

enum SubCmd : uint8_t {
    // SYS_DRIVE
    SUB_JUNCTION_DECISION = 0x01,
    // SYS_SENSOR
    SUB_DATA              = 0x01,   // distance [0..1], IR [2], optional binary RFID UID [3..]
    SUB_JUNCTION          = 0x02,   // eksisterende: data[0] != 0 betyder i kryds
    SUB_UL_REQUEST        = 0x03,   // gammel: forespørgsel om ultralyd
    SUB_UL_RESPONSE       = 0x04,   // gammel: svar, data[0..1] = afstand i cm
    SUB_JUNCTION_RESPONSE = 0x06,   // data[0] = request-ID, data[1] = pickup-beslutning

    // SYS_RFID
    SUB_RFID_UID          = 0x01,   // eksisterende: data = chip-UID
    SUB_RFID_REQUEST      = 0x02,   // gammel: forespørgsel om RFID-chip
    SUB_RFID_RESPONSE     = 0x03,   // legacy decision; extended: request-ID, decision, CRC16

    // SYS_STATE
    SUB_PICKUP_REQUEST    = 0x01,   // extended request: request-ID, UID, CRC16
    SUB_JUNCTION_REQUEST = 0x02,   // data[0] = request-ID
    SUB_MANUEL_SCREEN = 0x03,
    SUB_AUTO_SCREEN = 0x04,
    SUB_TERMINAL_SCREEN = 0x05,
    SUB_MANUEL_STATE = 0x06,
    SUB_AUTO_STATE = 0x07,
    SUB_READY_TO_DRIVE = 0x08,
    SUB_ROUTE_FINISHED = 0x09,     // data[0] = request-ID ved junction-svar

    // SYS_MANUEL_DRIVE
    SUB_STOP = 0x01,
    SUB_FORWARD_RIGHT = 0x02,
    SUB_FORWARD_LEFT = 0x03,
    SUB_BACKWARD_RIGHT = 0x04,
    SUB_BACKWARD_LEFT = 0x05,
    SUB_FORWARD = 0x06,
    SUB_BACKWARD = 0x07,

    // SYS_MANUEL_ARM
    SUB_ARM_UP = 0x01,
    SUB_ARM_DOWN = 0x02,
    SUB_ARM_GRIP = 0x03,
    SUB_ARM_RELEASE = 0x04,
    SUB_ARM_SHAKE = 0x05,





    // SYS_SYSTEM
    SUB_STATUS            = 0x01,   // eksisterende: data[0] = CollectionStatus
    SUB_ACK               = 0x04    // command ID, accepted flag, CRC16
 
};

enum class CollectionStatus : uint8_t {
    IDLE = 0x00, IN_PROGRESS = 0x01, DONE = 0x02, FAILED = 0x03, UNKNOWN = 0xFF
};

class IF_arduino {
private:
    static const uint8_t MAX_DATA_LENGTH = IF_MAX_DATA_LENGTH;

    enum class ReceiveState : uint8_t {
        WaitingForStart,
        Command,
        Length,
        Payload,
        Checksum
    };

    ReceiveState receiveState_ = ReceiveState::WaitingForStart;
    uint8_t receiveCommand_ = 0;
    uint8_t receiveLength_ = 0;
    uint8_t receiveIndex_ = 0;
    uint8_t receivePayload_[IF_MAX_DATA_LENGTH]{};
    uint32_t lastReceiveByteAt_ = 0;

    bool parseAndValidate();
    void resetReceiveState();
    uint16_t calculateCrc16(uint8_t command, const uint8_t* data, uint8_t len);
    // Flag for at indikere, om en pakke er tilgængelig. Sættes til sand, når en pakke er modtaget og valideret.
    bool packetAvailable = false;
    // Til at sende bytes via UART på ATmega
    void writePhysicalByteAtMega(uint8_t byte);
    // Fælles funktion til at samle og sende data via UART
    // (Startbyte, CMD, LEN, DATA, CHECKSUM)
    uint8_t calculateChecksum(uint8_t cmd, uint8_t len, const uint8_t* dataPayload);

    // Den sidst modtagne gyldige pakke
    uint8_t rxSystem = 0;
    uint8_t rxSubCmd = 0;
    uint8_t rxLen = 0;
    uint8_t rxData[IF_MAX_DATA_LENGTH];

public:
     //Konstruktoer
    IF_arduino() {}
    // Destruktor
    ~IF_arduino() {};

    void begin(unsigned long baud = 9600); // Initialiserer UART-kommunikation med den angivne baudrate
    bool receiveDataAtMega();
    void clearPacket() { packetAvailable = false; }

    uint8_t getRxSystem() const { return rxSystem; }
    uint8_t getRxSubCmd() const { return rxSubCmd; }
    uint8_t getRxLen() const { return rxLen; }
    const uint8_t* getRxData() const { return rxData; }
    bool validateCommandEnvelope(uint16_t& commandId);
    void sendCommandAck(uint16_t commandId, bool accepted);
    uint16_t calculatePacketCrc(
        uint8_t system, uint8_t subCmd, const uint8_t* data, uint8_t len);
    
    void sendError(uint8_t errorCode);
    void sendDataAtMega(uint8_t system, uint8_t subCmd, const uint8_t* dataPayload, uint8_t len);

    // Sensordata og status til Pi'en
    void sendData(uint16_t distanceCm, uint8_t IR_status, const char* RFID_uid);
    void sendJunction(bool atJunction);
    void sendRFIDUid(const uint8_t* uid, uint8_t len);
    void sendStatus(CollectionStatus status);

    // Funktioner til at sende forespørgsler
    //void sendCommand(const arduinoCommand &cmd);

    //ULStatus requestULStatus();
    //bool requestAtJunction();
    //CollectionStatus receiveStatus();

    // Funktioner til at sende forespørgsler og modtage status
    //void requestPickUp(const uint8_t *data, uint8_t len);
    //void requestRFIDChip(const uint8_t *data, uint8_t len);
    //void requestCollection(const uint8_t *data, uint8_t len);  

 

};

#endif 