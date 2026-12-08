#include "IF_motorDriver.h"
#include <avr/io.h>
 
namespace {
    // Skalerer 8-bit hastighed til 80% med heltalsregning (undgår floating-point på AVR)
    constexpr uint8_t scaleToAdjust(uint8_t value) {
    return static_cast<uint8_t>((static_cast<uint16_t>(value) * 8U) / 10U);
    }

    // Skalerer 8-bit hastighed til 50% med heltalsregning (undgår floating-point på AVR)
    constexpr uint8_t scaleToSixtyPercent(uint8_t value) {
    return static_cast<uint8_t>((static_cast<uint16_t>(value) * 6U) / 10U);
    }
    
    // Skalerer 8-bit hastighed til 50% med heltalsregning (undgår floating-point på AVR)
    constexpr uint8_t scaleTo(uint8_t value) {
    return static_cast<uint8_t>((static_cast<uint16_t>(value) * 4U) / 10U);
    }
}
  
void IF_motorDrive::init() {
// Sætter retnings-pins til udgang på deres respektive porte
DDRE |= (1 << LEFT_IN1_BIT) | (1 << LEFT_IN2_BIT);
DDRC |= (1 << RIGHT_IN1_BIT);
DDRD |= (1 << RIGHT_IN2_BIT);
  
// Sætter standby-pin (STBY) og PWM-pins (PD5 = OC1A, PD4 = OC1B) til udgang
DDRD |= (1 << STBY_BIT) | (1 << PWM_LEFT_BIT) | (1 << PWM_RIGHT_BIT);
  
// Timer1 i 8-bit Fast PWM mode (WGM12:0 = 5 -> TOP = 0x00FF / 255), så 0-255 matcher 8-bit duty cycle
// COM1A1 og COM1B1 sætter ikke-inverteret PWM på OC1A (PD5) og OC1B (PD4):
// udgangen sættes høj ved BOTTOM (TCNT1 = 0) og nulstilles ved compare match (OCR1A / OCR1B)
TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM10);
 
// WGM12 aktiverer Fast PWM 8-bit; CS11 | CS10 sætter prescaler til 64
// Ved 8 MHz clock giver 8.000.000 / 64 / 256 ca. 488 Hz PWM-frekvens (ved 16 MHz ca. 976 Hz)[cite: 7]
TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);
 
// Starter med nul duty cycle på begge compare-registre
OCR1A = 0;
OCR1B = 0;
  
// Aktivér motordriveren (STBY høj) og sørg for at motorerne er stoppet ved opstart
PORTD |= (1 << STBY_BIT);
stopMotors();
}
  
void IF_motorDrive::setLeftDirection(Dir dir) {
if (dir == Dir::Forward) {
PORTE &= ~(1 << LEFT_IN2_BIT); // Venstre IN2 lav
PORTE |= (1 << LEFT_IN1_BIT); // Venstre IN1 høj -> fremad
} else {
PORTE &= ~(1 << LEFT_IN1_BIT); // Venstre IN1 lav
PORTE |= (1 << LEFT_IN2_BIT); // Venstre IN2 høj -> bagud
}
}
  
void IF_motorDrive::setRightDirection(Dir dir) {
if (dir == Dir::Forward) {
PORTC &= ~(1 << RIGHT_IN1_BIT); // Højre IN1 lav
PORTD |= (1 << RIGHT_IN2_BIT); // Højre IN2 høj -> fremad
} else {
PORTD &= ~(1 << RIGHT_IN2_BIT); // Højre IN2 lav
PORTC |= (1 << RIGHT_IN1_BIT); // Højre IN1 høj -> bagud
}
}
  
void IF_motorDrive::setLeftPwm(uint8_t duty) {
// Sætter duty cycle (0-255 = 0-100%) på OC1A (PD5 / venstre motor)[cite: 6]
OCR1A = duty;
}
 
void IF_motorDrive::setRightPwm(uint8_t duty) {
// Sætter duty cycle (0-255 = 0-100%) på OC1B (PD4 / højre motor)[cite: 6]
OCR1B = duty;
}
  
void IF_motorDrive::driveStraight() {
// Begge motorer kører fremad med deres konfigurerede hastigheder
setLeftDirection(Dir::Forward);
setRightDirection(Dir::Forward);
setLeftPwm(m_speedLeft);
setRightPwm(m_speedRight);
}

void IF_motorDrive::driveStraightSlow() {
    // Begge motorer kører fremad med 50%
    setLeftDirection(Dir::Forward);
    setRightDirection(Dir::Forward);
    setLeftPwm(scaleToSixtyPercent(m_speedLeft));
    setRightPwm(scaleToSixtyPercent(m_speedRight));
}

  
void IF_motorDrive::turnLeft() {
// Drejer til venstre ved at stoppe venstre hjul og køre højre hjul fremad
setLeftDirection(Dir::Forward);
setRightDirection(Dir::Forward);
setLeftPwm(0);
setRightPwm(m_speedRight);
}
  
void IF_motorDrive::turnRight() {
// Drejer til højre ved at køre venstre hjul fremad og stoppe højre hjul
setLeftDirection(Dir::Forward);
setRightDirection(Dir::Forward);
setRightPwm(0);
setLeftPwm(m_speedLeft);
}
  
void IF_motorDrive::driveStraightBack() {
// Begge motorer kører bagud med deres konfigurerede hastigheder
setLeftDirection(Dir::Backward);
setRightDirection(Dir::Backward);
setLeftPwm(scaleToSixtyPercent(m_speedLeft)); 
setRightPwm(scaleToSixtyPercent(m_speedRight)); 
}
  
void IF_motorDrive::turnLeftBack() {
// Bakker til venstre: højre motor bagud, venstre motor stop
setLeftDirection(Dir::Backward);
setRightDirection(Dir::Backward);
setLeftPwm(0); // Venstre motor kører langsommere for at dreje
setRightPwm(scaleToSixtyPercent(m_speedRight)); 
}
  
void IF_motorDrive::turnRightBack() {
// Bakker til højre: venstre motor bagud, højre motor stop
setLeftDirection(Dir::Backward);
setRightDirection(Dir::Backward);
setLeftPwm(scaleToSixtyPercent(m_speedLeft));
setRightPwm(0); // Højre motor kører langsommere for at dreje
}
  
void IF_motorDrive::stopMotors() {
// Nulstiller PWM-output først og slukker derefter retningsbenene
setLeftPwm(0);
setRightPwm(0);
  
PORTE &= ~((1 << LEFT_IN1_BIT) | (1 << LEFT_IN2_BIT));
PORTC &= ~(1 << RIGHT_IN1_BIT);
PORTD &= ~(1 << RIGHT_IN2_BIT);
}
  
void IF_motorDrive::turnRightAtJunction() {
// Drejer på stedet til højre: venstre fremad, højre bagud
setLeftDirection(Dir::Forward);
setRightDirection(Dir::Forward);
setLeftPwm(m_speedLeft);
setRightPwm(0);
}
  
void IF_motorDrive::turnLeftAtJunction() {
// Drejer på stedet til venstre: venstre bagud, højre fremad
setLeftDirection(Dir::Forward);
setRightDirection(Dir::Forward);
setLeftPwm(0);
setRightPwm(m_speedRight);
}
  
void IF_motorDrive::adjustLeft() {
    // Dæmper venstre motor for at rette kursen op
    setLeftDirection(Dir::Forward);
    setRightDirection(Dir::Forward);
    setLeftPwm(scaleToAdjust(m_speedLeft));
    setRightPwm(m_speedRight);
}

void IF_motorDrive::adjustRight() {
    // Dæmper højre motor for at rette kursen op
    setLeftDirection(Dir::Forward);
    setRightDirection(Dir::Forward);
    setLeftPwm(m_speedLeft);
    setRightPwm(scaleToAdjust(m_speedRight));
}

void IF_motorDrive::adjustLeftBack() {
// Dæmper venstre motor til 80% for at rette kursen op
setLeftDirection(Dir::Backward);
setRightDirection(Dir::Backward);
setLeftPwm(scaleToSixtyPercent(m_speedLeft));
setRightPwm(scaleToSixtyPercent(m_speedRight));
}
  
void IF_motorDrive::adjustRightBack() {
// Dæmper højre motor til 80% for at rette kursen op
setLeftDirection(Dir::Backward);
setRightDirection(Dir::Backward);
setLeftPwm(scaleToSixtyPercent(m_speedLeft));
setRightPwm(scaleToSixtyPercent(m_speedRight));
}
  
//Bremse kode:
void IF_motorDrive::brakeMotors() {
    // Kortslut motorerne: begge retningsben høje og fuld PWM
    PORTE |= (1 << LEFT_IN1_BIT) | (1 << LEFT_IN2_BIT);
    PORTC |= (1 << RIGHT_IN1_BIT);
    PORTD |= (1 << RIGHT_IN2_BIT);
    setLeftPwm(255);
    setRightPwm(255);
}
