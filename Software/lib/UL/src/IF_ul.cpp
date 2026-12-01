#include "IF_ul.h"


void IF_ultralyd::setup() {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  Serial.begin(9600);
}

//returnerer distance i cm
double IF_ultralyd::get_distance()  {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    duration = pulseIn(echoPin, HIGH, 30000UL);
    if (duration == 0) {
        return 0.0;
    }

    distance = (duration * 0.0343) / 2.0;
    return distance;
}