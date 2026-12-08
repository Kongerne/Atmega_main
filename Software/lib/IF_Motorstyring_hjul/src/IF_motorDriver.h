#ifndef IF_MOTORDRIVER_H
#define IF_MOTORDRIVER_H

#include <Arduino.h>
#include <stdint.h>

class IF_motorDrive {
public:
    enum class Dir : uint8_t {
        Forward,
        Backward
    };

    IF_motorDrive(uint8_t speedLeft, uint8_t speedRight)
        : m_speedLeft(speedLeft), m_speedRight(speedRight) {}

    void init();

    // Kørsel fremad
    void driveStraight();
    void driveStraightSlow();
    void turnLeft();
    void turnRight();

    // Kørsel bagud
    void driveStraightBack();
    void turnLeftBack();
    void turnRightBack();

    // Manøvrer og stop
    void stopMotors();
    void turnRightAtJunction();
    void turnLeftAtJunction();

    // Korrektion af kurs (80% hastighed på den valgte side)
    void adjustLeft();
    void adjustRight();
    void adjustLeftBack();
    void adjustRightBack();

    //Brake motors
    void brakeMotors();

    // Hastigheds-getters og -setters
    uint8_t getSpeedLeft() const { return m_speedLeft; }
    uint8_t getSpeedRight() const { return m_speedRight; }

    void setSpeedLeft(uint8_t speed) { m_speedLeft = speed; }
    void setSpeedRight(uint8_t speed) { m_speedRight = speed; }

private:
    static constexpr uint8_t LEFT_IN1_BIT  = PE1; // AIN1_hjul (ben 8)
    static constexpr uint8_t LEFT_IN2_BIT  = PE0; // AIN2_hjul (ben 7)
    static constexpr uint8_t RIGHT_IN1_BIT = PC0; // BIN1_hjul (ben 19)
    static constexpr uint8_t RIGHT_IN2_BIT = PD3; // BIN2_hjul (ben 12)

    static constexpr uint8_t PWM_LEFT_BIT  = PD4; // PWMA_hjul (ben 14)
    static constexpr uint8_t PWM_RIGHT_BIT = PD5; // PWMB_hjul (ben 13)
    static constexpr uint8_t STBY_BIT      = PD2; // STBY_hjul (ben 11)


    uint8_t m_speedLeft;
    uint8_t m_speedRight;

    void setLeftDirection(Dir dir);
    void setRightDirection(Dir dir);
    void setLeftPwm(uint8_t duty);
    void setRightPwm(uint8_t duty);
};

#endif