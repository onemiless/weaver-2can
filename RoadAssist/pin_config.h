#pragma once

// Waveshare ESP32-S3-CAN-2CH CAN_1 / ESP32-S3 TWAI (logical CAN B)
#define CAN_TX 15
#define CAN_RX 16

// Waveshare ESP32-S3-CAN-2CH CAN_2 / XL2515 (logical CAN A)
#define SPI_SCLK 21
#define SPI_MOSI 41
#define SPI_MISO 42

#define MCP2515_CS 17
#define MCP2515_SCLK SPI_SCLK
#define MCP2515_MOSI SPI_MOSI
#define MCP2515_MISO SPI_MISO

// XL2515 is reset through its SPI RESET command; it has no reset GPIO here.
#define MCP2515_RST -1
