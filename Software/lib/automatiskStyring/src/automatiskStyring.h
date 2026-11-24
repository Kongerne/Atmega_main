#pragma once
#include "state.h"
#include "IF_motorDriver.h"

class automatiskStyring{
    public:
        automatiskStyring(state*, IF_motorDrive*); //ctor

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

};

