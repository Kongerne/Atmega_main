#include "automatiskStyring.h"


//ctor
automatiskStyring::automatiskStyring(state* s, IF_motorDrive* md) : state_(s),  IF_motorDrive_(md) {}

void automatiskStyring::stop() {
    //do stopped type shit
    IF_motorDrive_->stopMotors();
    
}

void automatiskStyring::followLine() {
    //do follow line type shit
    IF_motorDrive_->driveStraight(); //bare til test
}

void automatiskStyring::followLineBackwards() {
    //do follow line backwards stuff
}

void automatiskStyring::atContainer() {
    //do UC2, opsamler affaldsbeholder
}

void automatiskStyring::turnRightAtJunction() {
    //turn right at junction type shit
    IF_motorDrive_->turnRightAtJunction();
}

void automatiskStyring::turnLeftAtJunction() {
    //turn left at junction type shit
    IF_motorDrive_->turnLeftAtJunction();
}

