// TFT_eSPI User Setup for ESP32 with ILI9341 Display
// This file is included by TFT_eSPI library

#define USER_SETUP_INFO "ESP32_ILI9341"

// Driver
#define ILI9341_DRIVER

// Display resolution
#define TFT_WIDTH  240
#define TFT_HEIGHT 320

// Force VSPI (not HSPI)
#define USE_HSPI_PORT 0

// ESP32 Pin Configuration (Hardware VSPI)
// MOSI = GPIO 23
// MISO = GPIO 19
// SCK  = GPIO 18

#define TFT_MISO 19
#define TFT_MOSI 23
#define TFT_SCLK 18
#define TFT_CS   15  // Chip select control pin
#define TFT_DC    2  // Data Command control pin
#define TFT_RST   4  // Reset pin

// Touch controller (XPT2046) - shares SPI bus
#define TOUCH_CS 5

// SPI Frequency
#define SPI_FREQUENCY       10000000  // 10MHz for display (lowered for stability)
#define SPI_READ_FREQUENCY  10000000  // 10MHz for reading
#define SPI_TOUCH_FREQUENCY  2500000  // 2.5MHz for touch controller

// Fonts
#define LOAD_GLCD   // Font 1. Original Adafruit 8 pixel font needs ~1820 bytes in FLASH
#define LOAD_FONT2  // Font 2. Small 16 pixel high font, needs ~3534 bytes in FLASH, 96 characters
#define LOAD_FONT4  // Font 4. Medium 26 pixel high font, needs ~5848 bytes in FLASH, 96 characters
#define LOAD_FONT6  // Font 6. Large 48 pixel high font, needs ~2666 bytes in FLASH, only characters 1234567890:-.apm
#define LOAD_FONT7  // Font 7. 7 segment 48 pixel high font, needs ~2438 bytes in FLASH, only characters 1234567890:.
#define LOAD_FONT8  // Font 8. Large 75 pixel high font needs ~3256 bytes in FLASH, only characters 1234567890:-.
#define LOAD_GFXFF  // FreeFonts. Include access to the 48 Adafruit_GFX free fonts FF1 to FF48 and custom fonts

#define SMOOTH_FONT
