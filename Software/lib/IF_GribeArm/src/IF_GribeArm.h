#pragma once

#include <Arduino.h>


class IF_GribeArm
{
public:
    IF_GribeArm() {}
    void begin();

    bool home_M(uint8_t speed);                   //kaldes i setup når bilen startes, retunere true når den er færdig
    bool home_K(uint8_t speed);                   //kaldes i setup når bilen startes, retunere true når den er færdig
    void gripContainer();       
    void liftContainer(uint8_t speed);
    void shakeContainer();         //ruster containeren 5 gange
    void putDownContainer();
    void releaseContainer(uint8_t speed);

//private: 
    void setMotorM(int16_t speed); // -255..255, arm
    void setMotorK(int16_t speed); // -255..255, klo
    int32_t getPosM();             // læsning af encoder på motor
    int32_t getPosK();             // læsning af encoder på kloen
    bool moveToM(int32_t target, int16_t speed);  // bevæger armen til target grader
    bool moveToK(int32_t target, int16_t speed);  // bevæger kloen til target grader
    bool home_limit_state();       // status af knap
    bool knp_klo_state();          // status af knap på klo


};