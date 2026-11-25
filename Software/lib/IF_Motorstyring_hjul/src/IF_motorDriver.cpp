#include "IF_motorDriver.h"

//PINS (passer til kredsløbsdiagrammet)
//Det antages, at motor A (AIN/PWMA) er venstre, og motor B (BIN/PWMB) er højre
static constexpr uint8_t LEFT_IN1  = PE1;   //AIN1_hjul (PORTE)
static constexpr uint8_t LEFT_IN2  = PE0;   //AIN2_hjul (PORTE)
static constexpr uint8_t RIGHT_IN1 = PC0;   //BIN1_hjul (PORTC)
static constexpr uint8_t RIGHT_IN2 = PD3;   //BIN2_hjul (PORTD)

static constexpr uint8_t STBY_HJUL = PD2;   //Standby til H-broen (PORTD)
static constexpr uint8_t PWMB_HJUL = PD4;   //OC1B (PORTD)
static constexpr uint8_t PWMA_HJUL = PD5;   //OC1A (PORTD)


//Initiering af motor
void IF_motorDrive::init() {
    //Sætter pins til output - Pins kan justeres over denne.
    DDRE |= (1 << LEFT_IN1) | (1 << LEFT_IN2);
    DDRC |= (1 << RIGHT_IN1);
    //PWM-pins til udgang - PD5 = OC1A og PD4 = OC1B er fastlagt af Timer1's hardware.
    DDRD |= (1 << RIGHT_IN2) | (1 << STBY_HJUL) | (1 << PWMA_HJUL) | (1 << PWMB_HJUL);

    // Timer1 i Fast PWM 8-bit (mode 5: WGM13:0 = 0101, TOP = 255).
    // COM1A1/COM1B1 = 1 og COM1x0 = 0: ikke-inverteret PWM.
    // OC1A (PD5) og OC1B (PD4) kobles fra PORTD til timeren:
    // pinden sættes ved BOTTOM (TCNT1 = 0) og nulstilles ved compare match (TCNT1 = OCR1x).
    TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM10);
    //Prescaler sat til 64 (PWM-frekvens ca. 488 Hz (8MHz/64/256)) 8 bit PWM, så 0-255 = 0-100% duty cycle.
    TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);

    //Starter med motor slukket
    stopMotors();
    //Aktiverer H-broen (STBY skal være høj, ellers kører motorerne ikke)
    PORTD |= (1 << STBY_HJUL);
}

//Opsætning af venstre og højre motor. Dir til bagud/fremad. speed = hastighed
//IN1 og IN2 = retningsindgange på h-broen -> In1 = 1 og in2 = 0 fremad. Kan evt. ændres hvis ikke matcher opsætning
void IF_motorDrive::setLeft(Dir dir, uint8_t speed) {
    if (dir == Dir::Forward) {
        PORTE &= ~(1 << LEFT_IN2);
        PORTE |=  (1 << LEFT_IN1);
        //Kører fremad
    } else {
        PORTE &= ~(1 << LEFT_IN1);
        PORTE |=  (1 << LEFT_IN2);
        //Kører bagud
    }
    OCR1A = speed;
    //Compare sættes lig speed. Ved 255 = 100%
    //OCR1A er compare for venstre motor (PWMA)
}

//Se setLeft. Retningen er spejlvendt ift. venstre, så fremad er IN1 = 0 og IN2 = 1
void IF_motorDrive::setRight(Dir dir, uint8_t speed) {
    if (dir == Dir::Forward) {
        PORTC &= ~(1 << RIGHT_IN1);
        PORTD |=  (1 << RIGHT_IN2);
        //Kører fremad
    } else {
        PORTD &= ~(1 << RIGHT_IN2);
        PORTC |=  (1 << RIGHT_IN1);
        //Kører bagud
    }
    OCR1B = speed;
    //Compare sættes lig speed. Ved 255 = 100%
    //OCR1B er compare for højre motor (PWMB)
}

//Fremad
void IF_motorDrive::driveStraight() {
//Begge motorer skal køre fremad, så bilen kører lige
    setLeft(Dir::Forward, m_speedLeft);
    setRight(Dir::Forward, m_speedRight);
}

void IF_motorDrive::turnLeft() {
//Kun højre motor kører fremad
    setLeft(Dir::Forward, 0);
    setRight(Dir::Forward, m_speedRight);
}

void IF_motorDrive::turnRight() {
//Kun venstre motor kører fremad
    setLeft(Dir::Forward, m_speedLeft);
    setRight(Dir::Forward, 0);
}

//Bagud kørsel
void IF_motorDrive::driveStraightBack() {
//Begge motorer kører bagud med hver deres indstillede hastighed.
    setLeft(Dir::Backward, m_speedLeft);
    setRight(Dir::Backward, m_speedRight);
}

void IF_motorDrive::turnLeftBack() {
//Kun højre motor kører bagud
    setLeft(Dir::Backward, 0);
    setRight(Dir::Backward, m_speedRight);
}

void IF_motorDrive::turnRightBack() {
//Kun venstre motor kører bagud
    setLeft(Dir::Backward, m_speedLeft);
    setRight(Dir::Backward, 0);
}

//Håndtering
void IF_motorDrive::stopMotors() {
    //Stopper motor ved at sætte compare til 0
    OCR1A = 0;
    OCR1B = 0;

    //Sætter alle retningsindgange lave, så H-broens udgange stopper
    PORTE &= ~((1 << LEFT_IN1) | (1 << LEFT_IN2));
    PORTC &= ~(1 << RIGHT_IN1);
    PORTD &= ~(1 << RIGHT_IN2);
}

void IF_motorDrive::turnRightAtJunction() {
    // Drej på stedet til højre: venstre frem, højre bagud.
    // Funktionen STARTER kun drejet. Hovedløkken stopper det (IR-sensor eller timer).
    setLeft(Dir::Forward, m_speedLeft);
    setRight(Dir::Backward, m_speedRight);
}

void IF_motorDrive::turnLeftAtJunction() {
    // Drej på stedet til venstre: venstre bagud, højre frem.
    // Funktionen STARTER kun drejet. Hovedløkken stopper det (IR-sensor eller timer).
    setLeft(Dir::Backward, m_speedLeft);
    setRight(Dir::Forward, m_speedRight);
}

//Retter bilen op mod venstre, så den følger banen.
//Venstre motor sættes ned til 80%, højre motor sættes til normal hastighed
void IF_motorDrive::adjustLeft() {
    uint8_t adjust = (uint16_t)m_speedLeft * 4 / 5;
    setLeft(Dir::Forward, adjust);
    setRight(Dir::Forward, m_speedRight);
}

//Retter bilen op mod højre, så den følger banen.
//Højre motor sættes ned til 80%, venstre motor sættes til normal hastighed
void IF_motorDrive::adjustRight() {
    uint8_t adjust = (uint16_t)m_speedRight * 4 / 5;
    setLeft(Dir::Forward, m_speedLeft);
    setRight(Dir::Forward, adjust);
}