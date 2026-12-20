/*
 * WADC.h
 *
 *  Created on: Nov 9, 2026
 *      Author: Aubrey Perez
 *
 *  Header file for the weight ADC (WADC) driver. None of the functions intended to block code. StartADC
 *  and ResetADC expected to be near instantaneous. GetData expected to take as long as the ADC SPI interface
 *  is programmed to take. Functions will include timeout errors.
 */

#include <stdint.h>
#include "main.h"

#ifndef WADC_H_
#define WADC_H_

class WADC {       // The class - Allows the creation of an external ADC (specifically the weight ADC - WADC)
  public:             // Access specifier
	TIM_HandleTypeDef *TIM_handle;  // Which timer to use
	SPI_HandleTypeDef *SPI_handle; // Which SPI "port" to use
	GPIO_TypeDef *GPIO_CS; // GPIO port for CS
    uint32_t CS_PIN;          // chip select pin
    uint32_t RESET;       // total reset pin
    uint32_t PWDN;        // power-down pin
    uint32_t DRDY;        // single-use ready pin
    uint32_t SCLK;        // clock pin
    uint32_t DOUT_DRDY;   // multi-use ready/ MISO pin
    uint32_t DIN;         // MOSI pin

    // Methods
    void StartADC(); // Starts the WADC (sets CS pin to low)
    void StopADC();  // Stops the WADC (sets the CS pin to high)
    void ConfigADC(uint8_t value); // write to the INPMUX register to select which AINx values to read
    int32_t GetData();  // Gets data from ADC
    void WriteRegister(uint8_t address, uint8_t value); // write something to a specific register
    void IDcheck();



};

#endif /* WADC_H_ */





