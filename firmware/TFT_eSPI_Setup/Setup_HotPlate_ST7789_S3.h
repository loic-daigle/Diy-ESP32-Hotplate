// Hot Plate: ESP32-S3-WROOM + 1.47" ST7789 IPS 172x320 (pins from the board schematic)

#define USER_SETUP_INFO "Setup_HotPlate_ST7789_S3"

#define ST7789_DRIVER

// Portrait dimensions. TFT_eSPI only applies this panel's 34 pixel RAM offset when
// the width is 172, so these must not be swapped even though the UI runs landscape.
#define TFT_WIDTH  172
#define TFT_HEIGHT 320

// This panel showed red as blue with TFT_RGB
#define TFT_RGB_ORDER TFT_BGR

// Without this, ESP32 core 3.x resolves the S3 SPI port to 0 and tft.init() crashes
#define USE_FSPI_PORT

#define TFT_MOSI 35
#define TFT_SCLK 36
// Must not be -1: on the S3, TFT_eSPI rewrites that to TFT_MOSI, and ESP32 core 3.x
// then stops the SPI bus when the shared pin is reassigned, hanging tft.init().
// IO37 is the board's MISO net. The display never drives it.
#define TFT_MISO 37
#define TFT_CS   10
#define TFT_DC   11
#define TFT_RST  12

// TFT_BL is not defined: the backlight is wired permanently on through R1

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_FONT6
#define LOAD_FONT7
#define LOAD_FONT8
#define LOAD_GFXFF
#define SMOOTH_FONT

#define SPI_FREQUENCY  27000000
