/*
 * WADC.cpp
 *
 *  Created on: Nov 17, 2026
 *      Author: Aubrey Perez
 */

#include "main.h"
#include "WADC.h"

void WADC::ConfigADC(uint8_t value){ // write to the INPMUX register to select which AINx values to read

	uint8_t tx[2] = {0x51, value};
	uint8_t rx[2];
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(SPI_handle, tx, rx, 2, 100);
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_SET);

}

void WADC::WriteRegister(uint8_t address, uint8_t value){ // write a value to a specific register given the address (GIVE IN HEX)

	uint8_t tx[2] = {0x40 + address, value}; // 0x40 is WREG command, address is register you want to write to, value is what you want to write
	uint8_t rx[2];
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(SPI_handle, tx, rx, 2, 100);
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_SET);

	}

void WADC::StartADC(){

	uint8_t tx[2] = {0x08, 0x00}; // Start actual ADC conversions
	uint8_t rx[2];
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(SPI_handle, tx, rx, 2, 100);
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_SET);

}

void WADC::StopADC(){ // Stop actual ADC conversions

	uint8_t tx[2] = {0x0A, 0x00};
	uint8_t rx[2];
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(SPI_handle, tx, rx, 2, 100);
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_SET);

}

int32_t WADC::GetData(){ // Read data from the RDATA register and return it

	uint8_t tx[5] = {0x12, 0x00, 0x00, 0x00, 0x00};
	uint8_t rx[5] = {};
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(SPI_handle, tx, rx, 5, 100);
	HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_SET);

	uint32_t raw =
	    ((uint32_t)rx[2] << 16) |
	    ((uint32_t)rx[3] << 8)  |
	    (uint32_t)rx[4];

	int32_t conversion = (raw & 0x800000)
	    ? (int32_t)(raw | 0xFF000000)
	    : (int32_t)raw;

	const double R_8  = 10120000; // Ohms
	const double R_9  = 10110000; // Ohms
	const double R_10 = 10020000; // Ohms
	const double gain = 1.0;  // Use the PGA gain actually configured

	double V_rat = static_cast<double>(conversion) / (8388608.0 * gain);

	double resistance = (R_8 * R_10 + R_10 * (R_9 + R_8) * V_rat) / (R_9 - (R_9 + R_8) * V_rat);

	double resistance_diff = resistance - 9786600.0; // ROUGH estimate - 9786600 Ohms at 0 grams
	double weight_g = resistance_diff / 9634.0; // weight in grams -> ~9634 Ohms for every gram

	return weight_g - 24.0;




}

void WADC::IDcheck(){

		uint8_t tx[3] = {0x20, 0x00, 0x00};
		uint8_t rx[3];
		HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_RESET);
		HAL_SPI_TransmitReceive(SPI_handle, tx, rx, 3, 100);
		HAL_GPIO_WritePin(GPIO_CS, CS_PIN, GPIO_PIN_SET);

}





