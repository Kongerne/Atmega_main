#include "automatiskStyring.h"
#include "state.h"
#include "IF_motorDriver.h"
#include "LDS.hpp"
#include "IF_ul.h"
#include "IF_arduino.h"
#include <Arduino.h>
#include "IF_GribeArm.h"
#include "IF_RFID.h"



#define WHEEL_SPEED 100 //wheel speed 100/255

// Global variables for routeMask and junctionIndex
extern uint8_t routeMask;
extern uint8_t junctionIndex;

bool readyForData = false; // Flag to indicate if data is ready to be sent
bool rtd = false;

state carState = STOPPED; // Initial state of the car
IF_motorDrive motorDrive(WHEEL_SPEED, WHEEL_SPEED); 
LDS lds(PIN_PA5, PIN_PA6, PIN_PA7);
IF_ultralyd UL;
IF_GribeArm arm;
IF_RFID rfid(14,17);
IF_arduino pi;
automatiskStyring autoStyring(&carState, &motorDrive, &lds, &UL, &arm, &rfid, &pi);

namespace {
bool isControlCommand(uint8_t system, uint8_t subCmd) {
    if (system == SYS_STATE) {
        return subCmd == SUB_MANUEL_SCREEN ||
               subCmd == SUB_AUTO_SCREEN ||
               subCmd == SUB_TERMINAL_SCREEN ||
               subCmd == SUB_MANUEL_STATE ||
               subCmd == SUB_AUTO_STATE ||
               subCmd == SUB_READY_TO_DRIVE;
    }
    if (system == SYS_MANUEL_DRIVE) {
        return subCmd >= SUB_STOP && subCmd <= SUB_BACKWARD;
    }
    if (system == SYS_MANUEL_ARM) {
        return subCmd >= SUB_ARM_UP && subCmd <= SUB_ARM_SHAKE;
    }
    return false;
}
}

void setup(){
    //setup pins, clock, uart, etc.
    noInterrupts();
    CLKPR = _BV(CLKPCE);
    CLKPR = 0;
    interrupts();

    motorDrive.init();
    lds.begin();
    pi.begin();
    UL.setup();
    arm.begin();    // dit funktionsnavn
    arm.home_K(200);
    arm.home_M(100);
    rfid.begin();
    arm.home_K(200); 
    arm.home_M(100); 
}

void loop(){

    static unsigned long lastSensorSend = 0;

    if (readyForData &&
        millis() - lastSensorSend > 1500)
    {
        lds.update();
        pi.sendData(
            UL.get_distance(),
            lds.getPattern(),
            rfid.readChip().c_str()
        );

        lastSensorSend = millis();
    }


    if(pi.receiveDataAtMega()) {
        const uint8_t rxSystem = pi.getRxSystem();
        const uint8_t rxSubCmd = pi.getRxSubCmd();
        const bool controlCommand = isControlCommand(rxSystem, rxSubCmd);
        bool processCommand = true;
        bool sendAck = false;
        bool commandAccepted = false;
        uint16_t commandId = 0;

        if (controlCommand && pi.getRxLen() != 0) {
            sendAck = pi.getRxLen() >= 2;
            commandAccepted =
                pi.getRxLen() == 4 && pi.validateCommandEnvelope(commandId);
            processCommand = commandAccepted;
        }

        if (sendAck) {
            pi.sendCommandAck(commandId, commandAccepted);
        }

        if(processCommand && rxSystem == SYS_STATE) {
            if(rxSubCmd == SUB_MANUEL_SCREEN) {
                readyForData = true; // Set the flag to indicate that data is ready to be sent
            }
            if(rxSubCmd == SUB_AUTO_SCREEN) {
                readyForData = false; // Set the flag to indicate that data is ready to be sent
            }
            if(rxSubCmd == SUB_TERMINAL_SCREEN) {
                readyForData = true;
            }
            if(rxSubCmd == SUB_MANUEL_STATE) {
                motorDrive.stopMotors(); // Stop the motors
                carState = MANUAL_CONTROL; // Set the car state to manual control 
            }
            if(rxSubCmd == SUB_AUTO_STATE) {
                if (carState == MANUAL_CONTROL) {
                    motorDrive.stopMotors();
                    carState = rtd ? FOLLOWING_LINE : STOPPED;
                } else {
                    carState = STOPPED; // Set the car state to automatic control
                }
            }
            if(rxSubCmd == SUB_READY_TO_DRIVE) {
                carState = FOLLOWING_LINE;
                rtd = true;
            }
            if(rxSubCmd == SUB_ROUTE_FINISHED) {
                motorDrive.stopMotors();
                carState = STOPPED;
                rtd = false;
            }
        }



        if(processCommand && rxSystem == SYS_MANUEL_DRIVE) {
            switch(rxSubCmd) {
                case SUB_STOP:
                    motorDrive.stopMotors();
                    break;
                case SUB_FORWARD_RIGHT:
                    motorDrive.turnRight();
                    break;
                case SUB_FORWARD_LEFT:
                    motorDrive.turnLeft();
                    break;
                case SUB_BACKWARD_RIGHT:
                    motorDrive.turnRightBack();
                    break;
                case SUB_BACKWARD_LEFT:
                    motorDrive.turnLeftBack();
                    break;
                case SUB_FORWARD:
                    motorDrive.driveStraight();
                    break;
                case SUB_BACKWARD:
                    motorDrive.driveStraightBack();
                    break;
                default:
                    break;
                }
            }
            
        if(processCommand && rxSystem == SYS_MANUEL_ARM) {
            switch(rxSubCmd) {
                case SUB_ARM_UP:
                    arm.liftContainer(130); // Move arm up
                    break;
                case SUB_ARM_DOWN:
                    arm.putDownContainer(); // Move arm down
                    break;
                case SUB_ARM_GRIP:
                    arm.gripContainer(); // Grip container
                    break;
                case SUB_ARM_RELEASE:
                    arm.releaseContainer(190); // Release container
                    break;
                case SUB_ARM_SHAKE:
                    arm.shakeContainer(); // Shake container
                    break;
                default:
                    break;
            }
        }

        pi.clearPacket();
     }


 


    //setup(); // Call setup() to initialize the system


    /*while(true){
        pi.sendJunction(true); // Send junction status to Raspberry Pi
        delay(2000); // Delay for 100 milliseconds
    }*/

    /* TIL AT MODTAGE DATA FRA PI'EN
        if (pi.receiveDataAtMega()) {
        if (pi.getRxSystem() == SYS_DRIVE &&
            pi.getRxSubCmd() == SUB_ROUTE &&
            pi.getRxLen() >= 1) {
            routeMask = pi.getRxData()[0] & 0x7F;   // kun 7 bit
            junctionIndex = 0;
        }
        pi.clearPacket();
    }
    */
            if(rtd){
                    switch(carState){
                case STOPPED:
                    autoStyring.stop();
                    rtd = false;
                    break;
                case FOLLOWING_LINE:
                    autoStyring.followLine();
                    break;
                case FOLLOWING_LINE_BACKWARDS:
                    autoStyring.followLineBackwards();
                    break;
                case AT_CONTAINER:
                    autoStyring.atContainer();
                    break;
                case TURNING_RIGHT_AT_JUNCTION:
                    autoStyring.turnRightAtJunction();
                    break;
                case TURNING_LEFT_AT_JUNCTION:
                    autoStyring.turnLeftAtJunction();
                    break;
                case MANUAL_CONTROL:
                    // Implement manual control logic here  
                    break;
                default:
                    carState = STOPPED; //if invalid state, stop the car
                    autoStyring.stop();
                    break;
                }
            }
    
    //IF_raspberry.readToBuffer()

    //IF_raspberry.handleCommands()

    //IF_raspberry.handleRequests()

}
