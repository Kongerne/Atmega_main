#include "../lib/automatiskStyring.h"
#include "../lib/state.h"
#include <Arduino.h>

state carState = STOPPED; 

int main(){
    
    //construct automatiskStyring object, give it a pointer to carState
    automatiskStyring autoStyring(&carState);

    //loop forever
    while(true){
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


    return 0;
}