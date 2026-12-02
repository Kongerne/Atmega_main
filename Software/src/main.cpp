#include "automatiskStyring.h"
#include "state.h"
#include "IF_motorDriver.h"
#include "LDS.hpp"
#include "IF_ul.h"
#include "IF_arduino.h"
#include <Arduino.h>
#include "IF_GribeArm.h"


#define WHEEL_SPEED 100 //wheel speed 100/255


state carState = FOLLOWING_LINE; 
IF_motorDrive motorDrive(WHEEL_SPEED, WHEEL_SPEED); 
LDS lds(PIN_PA5, PIN_PA6, PIN_PA7);
IF_ultralyd UL;
IF_GribeArm arm;
automatiskStyring autoStyring(&carState, &motorDrive, &lds, &UL, &arm);
IF_arduino pi;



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
}

void loop(){
    //setup(); // Call setup() to initialize the system

    /*while(true){
        pi.sendJunction(true); // Send junction status to Raspberry Pi
        delay(2000); // Delay for 100 milliseconds
    }*/
    
    switch(carState){
        case STOPPED:
            autoStyring.stop();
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
        default:
            carState = STOPPED; //if invalid state, stop the car
            autoStyring.stop();
            break;
        }


        
    //IF_raspberry.readToBuffer()

    //IF_raspberry.handleCommands()

    //IF_raspberry.handleRequests()

}