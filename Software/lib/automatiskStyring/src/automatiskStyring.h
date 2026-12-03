#pragma once
#include "state.h"
#include "IF_motorDriver.h"
#include "LDS.hpp"
#include "IF_ul.h"
#include "IF_GribeArm.h"
#include "IF_RFID.h"

class automatiskStyring{
    public:
        automatiskStyring(state*, IF_motorDrive*, LDS*, IF_ultralyd*, IF_GribeArm*, IF_RFID*); //ctor

        //functions to execute depending on current state
        void stop();
        void followLine();
        void followLineBackwards();
        void atContainer();
        void turnRightAtJunction();
        void turnLeftAtJunction();

    private:
        state* state_;
        IF_motorDrive* IF_motorDrive_;
        LDS* LDS_;
        IF_ultralyd* UL_;
        IF_GribeArm* arm_;
        IF_RFID* RFID_;


};

