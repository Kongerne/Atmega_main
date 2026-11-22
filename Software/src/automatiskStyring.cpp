#include "automatiskStyring.h"
#include <iostream>

//ctor
automatiskStyring::automatiskStyring(state* s) : state_(s) {}

void automatiskStyring::stopped() {
    //do stopped type shit
    std::cout << "Stopped!\n";
}

void automatiskStyring::followLine() {
    //do follow line type shit
}

void automatiskStyring::followLineBackwards() {
    //do follow line backwards stuff
}

void automatiskStyring::atContainer() {
    //do UC2, opsamler affaldsbeholder
}

void automatiskStyring::turnRightAtJunction() {
    //turn right at junction type shit
}

void automatiskStyring::turnLeftAtJunction() {
    //turn left at junction type shit
}

