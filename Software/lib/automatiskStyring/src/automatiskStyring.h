#pragma once
#include "state.h"
#include "IF_motorDriver.h"
#include "LDS.hpp"
#include "IF_ul.h"
#include "IF_GribeArm.h"
#include "IF_RFID.h"
#include "..\..\UART\IF_arduino.h"

class automatiskStyring{
    public:
        automatiskStyring(state*, IF_motorDrive*, LDS*, IF_ultralyd*, IF_GribeArm*, IF_RFID*, IF_arduino*); //ctor

        //functions to execute depending on current state
        void stop();
        void followLine();
        void followLineBackwards();
        void atContainer();
        void turnRightAtJunction();
        void turnLeftAtJunction();
        void handleJunctionResponse(bool enter);

    private:
        state* state_;
        IF_motorDrive* IF_motorDrive_;
        LDS* LDS_;
        IF_ultralyd* UL_;
        IF_GribeArm* arm_;
        IF_RFID* RFID_;
        IF_arduino* pi_;
        bool junctionWaiting_ = false;
        bool junctionResponseReceived_ = false;
        bool junctionEnter_ = false;


};

