#pragma once
#include "state.h"

class automatiskStyring{
    public:
        automatiskStyring(state*); //ctor

        //functions to execute depending on current state
        void stopped();
        void followLine();
        void followLineBackwards();
        void atContainer();
        void turnRightAtJunction();
        void turnLeftAtJunction();

    private:
        state* state_;

};

