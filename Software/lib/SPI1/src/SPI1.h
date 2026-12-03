#pragma once

#include <Arduino.h>

#ifndef SPI_MODE0
#define SPI_MODE0 0x00
#endif

// Dummy, gør SPISettings stadig kompilerer
struct SPISettings {
  SPISettings(uint32_t = 0, uint8_t = 0, uint8_t = 0) {}
};

class SPI1Class {
    public:
        void begin(){
            DDRD |= (1 << PD7) | (1 << PD6); // SCK (PD7), SS (PD6) output
            DDRE |= (1 << PE3); // MOSI (PE3) output
            DDRE &= ~(1 << PE2); // MISO (PE2) input

            SPCR1 = (1 << SPE) | (1 << MSTR); // SPE1=1, MSTR1=1, mode 0, MSB first, F_CPU/4
            SPSR1 = 0; 
        }

        //Bruges til at starte/slutte en sending
        void beginTransaction(SPISettings) {}
        void endTransaction() {}

        //Loop der sender og modtager data
        uint8_t transfer(uint8_t data) {
            SPDR1 = data;
            while (!(SPSR1 & (1 << 7))); //venter på at interupt flag bliver sat
            return SPDR1;
  }    
};

extern SPI1Class SPI;