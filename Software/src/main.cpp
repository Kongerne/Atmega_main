#include "../lib/automatiskStyring.h"
#include "../lib/state.h"

 state carState = STOPPED; 

int main(){
    //make state instance, initialize to state "STOPPED"
    //state carState = STOPPED; 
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

    }


    return 0;
}