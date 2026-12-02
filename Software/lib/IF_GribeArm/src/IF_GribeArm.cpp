#include "IF_GribeArm.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

//**********Variabler***********/
//bruger variabler
constexpr uint8_t std_speed = 80;//standard hastighed for armen og klo
constexpr uint8_t std_speed_slow = std_speed * 0.8; //80% af std_speed

//kalibering
constexpr uint8_t  nul_offset_M = 200;//motor position ved 0grader ved skraldespanden
constexpr uint8_t  max_offset_M = 0;//motor position ved 140grader

constexpr uint8_t  open_K = 70;//encoder position hvor kloen er åben
constexpr uint8_t  close_K = 120;//encoder position hvor kloen er åben


//**********PIN confirgurtion***********/
//driver enable pin
constexpr uint8_t  STBY_arm = PE6;

//Konfigurering af pins til klo
constexpr uint8_t  EN_H_A_K = PA1;
constexpr uint8_t  EN_H_B_K = PA2;
constexpr uint8_t  AIN1_K = PE5;
constexpr uint8_t  AIN2_K = PA0;
constexpr uint8_t  PWMA_K = PB6;

//Konfigurering af pins til motor
constexpr uint8_t  EN_W_A_M = PA3;
constexpr uint8_t  EN_W_B_M = PA4;
constexpr uint8_t  BIN1_M = PB0;
constexpr uint8_t  BIN2_M = PB5;
constexpr uint8_t  PWMB_M = PB7;

//limitswitch
constexpr uint8_t home_lim = PC7; 
constexpr uint8_t knp_klo = PE4; 

//**********ENCODER***********/
//Encoder setup
//Tæller positionen af encoderen, volatile fordi ISR ændre dem.
static volatile int32_t posK = 0; //EN_H_A_K, EN_H_B_K
static volatile int32_t posM = 0; //EN_H_A_M, EN_H_B_M

static uint8_t lastK, lastM;

//bruges til at tælle op og ned
static const int8_t qTable[16] = {
    0, +1, -1, 0,
    -1, 0, 0, +1,
    +1, 0, 0, -1,
    0, -1, +1, 0
};

//Interrupt
ISR(PCINT0_vect)
{
    uint8_t pa = PINA; //kigger på hele port A

    //flytter PA1 & PA2 ned til bit 0 & 1, beholder 2 sidste bit
    uint8_t k = (((pa >> EN_H_B_K) & 1) << 1) | ((pa >> EN_H_A_K) & 1);
    //gør det samme som over for PA3 & PA4
    uint8_t m = (((pa >> EN_W_B_M) & 1) << 1) | ((pa >> EN_W_A_M) & 1);

    //kigger i qTable om der er noget der har bevæget sig og i hvilken vej
    posK += qTable[(lastK << 2) | k]; 
    posM+= qTable[(lastM << 2) | m];

    //Gammer sidste "k/m"
    lastK = k;
    lastM = m;
}

//Constructor
IF_GribeArm::IF_GribeArm(){

    //Retning pins som output
    DDRE |= (1 << AIN1_K) | (1 << STBY_arm);
    DDRA |= (1 << AIN2_K);
    DDRB |= (1 << BIN1_M) | (1 << BIN2_M) | (1 << PWMA_K) | (1 << PWMB_M);

    //Limit switch som input, samt aktivere den interne pull-up modstand
    DDRC &= ~(1 << home_lim);
    PORTC |= (1 << home_lim);

    DDRE &= ~(1 << knp_klo);
    PORTE |= (1 << knp_klo);

    //Encider-pins som input
    DDRA &= ~((1 << EN_H_A_K) | (1 << EN_H_B_K) | (1 << EN_W_A_M) | (1 << EN_W_B_M));

    //Timer 3: fast PWM 8-bit, non inverting , prescaler 8
    PORTB |= (1 << PB7);
    PORTD |= (1 << PD2);
    TCCR3A = (1 << COM3A1) | (1 << COM3B1) | (1 << WGM30);
    TCCR3B = (1 << WGM32) | (1 << CS31);
    OCR3A = 0;   // motorer stoppet
    OCR3B = 0;

    //Encoder, læser start tilstand inden interrupt startes
    uint8_t pa = PINA; //kigger på hele port A
    //flytter PA1 & PA2 ned til bit 0 & 1, beholder 2 sidste bit
    lastK = (((pa >> EN_H_B_K) & 1) << 1) | ((pa >> EN_H_A_K) & 1);
    //gør det samme som over for PA3 & PA4
    lastM = (((pa >> EN_W_B_M) & 1) << 1) | ((pa >> EN_W_A_M) & 1);

    //slår change interrupt til på PA1-4
    PCMSK0 |= (1 << PCINT1) | (1 << PCINT2) | (1 << PCINT3) | (1 << PCINT4);
    //aktivere change interrupt for denne gruppe af pins
    PCICR |= (1 << PCIE0);

    sei();

    // sætter STBY høj
    PORTE |= (1 << STBY_arm);
}

//hjælpe funktioner

void IF_GribeArm::setMotorK(int16_t speed){//positiv åbner klo, negativ lukker 
    PORTE |= (1 << STBY_arm);

    if (knp_klo_state()){ //hvis kontakt er trykket 
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {posK = 0;}
    } 

    if (speed > 0){
        PORTE |=  (1 << AIN1_K);
        PORTA &= ~(1 << AIN2_K);
    }
    else if (speed < 0){
        PORTE &= ~(1 << AIN1_K);
        PORTA |=  (1 << AIN2_K);
        speed = -speed;
    }
    else {
        PORTE &= ~(1 << AIN1_K);
        PORTA &= ~(1 << AIN2_K);
    }

       

    if (speed > 255) speed = 255;
    OCR3A = speed;
}

void IF_GribeArm::setMotorM(int16_t speed){//positiv løfter arm, negativ sætter den ned
    PORTE |= (1 << STBY_arm);

    if (speed > 0){
        PORTB |=  (1 << BIN1_M);
        PORTB &= ~(1 << BIN2_M);
    }
    else if (speed < 0){
        PORTB &= ~(1 << BIN1_M);
        PORTB |=  (1 << BIN2_M);
        speed = -speed;
    }
    else {
        PORTB &= ~(1 << BIN1_M);
        PORTB &= ~(1 << BIN2_M);
    }


    if (home_limit_state()){ //hvis kontakt er trykket 
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {posM = 0;}
    }

    if (speed > 255) speed = 255;
    OCR3B = speed;
}

int32_t IF_GribeArm::getPosM(){
    int32_t p;
    //sørger for at der ikke bliver kaldt et interrupt mens position bliver læst da den består af 4 bytes, derfor bruges atomic.
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {p = posM;} 
    return p;
}

int32_t IF_GribeArm::getPosK(){
    int32_t p;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {p = posK;}
    return p;
}

bool IF_GribeArm::moveToM(int32_t target, int16_t speed){
    constexpr uint16_t timeoutMs = 3000;
    
    int32_t err = target - getPosM();
    if (err == 0) return true; //er allerde der
    
    int8_t sign = (err > 0) ? 1 : -1; //retning om moteren kør forlæns eller baglæns

    setMotorM(-sign * speed); //sætter hastighed på motoren den rigtige vej

    for (uint16_t t = 0; t < timeoutMs; t++)
    {
        err = target - getPosM();
        if ((sign > 0 && err <= 0) || (sign < 0 && err >= 0)){
            setMotorM(0); //nået target
            return true;
        }
        delay(1);
    }

    setMotorM(0);
    return false; //timeout

}

bool IF_GribeArm::moveToK(int32_t target, int16_t speed){
    constexpr uint16_t timeoutMs = 3000;
    
    int32_t err = target - getPosK();
    if (err == 0) return true; //er allerde der
    
    int8_t sign = (err > 0) ? 1 : -1; //retning om moteren kør forlæns eller baglæns

    setMotorK(-sign * speed); //sætter hastighed på motoren den rigtige vej

    for (uint16_t t = 0; t < timeoutMs; t++)
    {
        err = target - getPosK();
        if ((sign > 0 && err <= 0) || (sign < 0 && err >= 0)){
            setMotorK(0); //nået target
            return true;
        }
        delay(1);
    }

    setMotorK(0);
    return false; //timeout
}

//retunere stadie på limit knap
bool IF_GribeArm::home_limit_state(){ return !(PINC & (1 << home_lim));} 
//retunere stadie på klo knap
bool IF_GribeArm::knp_klo_state(){ return !(PINE & (1 << knp_klo));} 


//******************Hoved funktioner*****************/
bool IF_GribeArm::home_M(uint8_t speed){

    constexpr uint16_t timeoutMs = 3000;

    bool armHomed = false;

    setMotorM(speed); //ændre fortegn hvis køre den forkerte vej

    for (uint16_t t = 0; t < timeoutMs && !armHomed; t++)
    {
        
        if (!armHomed && home_limit_state()){ //hvis kontakt er trykket
            PORTB |=  (1 << BIN1_M);
            PORTB |=  (1 << BIN2_M);
            setMotorM(0); //nået target
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {posM = 0;}
            armHomed = true;
        }
        delay(2);
    }  

    setMotorM(0); // timeout hvis den ikke når knappen indefor 
    return armHomed;
}

bool IF_GribeArm::home_K(uint8_t speed){

    constexpr uint16_t timeoutMs = 3000;

    bool kloHomed = false;

    setMotorK(speed); //ændre fortegn hvis køre den forkerte vej

    for (uint16_t t = 0; t < timeoutMs && !kloHomed; t++)
    {
        if (!kloHomed && knp_klo_state()){ //hvis kontakt er trykket 
            setMotorK(0); //nået target
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {posK = 0;}
            kloHomed = true;
        }
        delay(2);
    }  
 
    setMotorK(0);
    return kloHomed;
}

void IF_GribeArm::gripContainer(){
    //moveToK(close_K, 190); //lukker kloen
    setMotorK(-220);
    setMotorM(30);
}

//slipper affaldsbeholder
void IF_GribeArm::releaseContainer(uint8_t speed){home_K(speed);}

//går til max position
void IF_GribeArm::liftContainer(uint8_t speed) {home_M(speed);}

//retunere til 0 position
void IF_GribeArm::putDownContainer() {moveToM(nul_offset_M, 50);}

//Ryster affaldsbeholder
void IF_GribeArm::shakeContainer(){
    
    int32_t pos = getPosM(); //gemmer start positionen
    constexpr int8_t ryst_grader = 5; //antal grader der bliver rystet med
    constexpr uint8_t speed = std_speed; //hastighed på rystning

    for (uint8_t i = 0; i<5; i++){
        if (!moveToM(pos-ryst_grader, speed)) break; //bryder løkken hvis den fejler move
        if (!moveToM(pos+ryst_grader, speed)) break;
    }

    moveToM(pos, speed); //tilbage til start position
}



