// SPI controller for the Alchitry Au SPI test (AlchitryAuTests/nucleo_spi/sck_sv),
// the NUCLEO-H723ZG version of Teensy_SPI (without the ILI9341 display).
//
// Loop: wait for DRQ from the Au, do one 196-byte SPI mode 1 transfer that
// sends the "quick brown fox" text on MOSI, and print what was sent and
// received as "TX: <hex>" / "RX: <hex>" lines on Serial (the ST-LINK virtual
// COM port, 115200 baud). serial_test.py --nucleo checks those lines.
//
// Serial commands (end with a newline):
//   f<MHz>   set SCK, e.g. "f75" (whole MHz, 2..MAX_SCK_MHZ)
//   ?        print the current SCK
//
// SCK: the H7 SPI divides its kernel clock by a power of two (2..256). This
// sketch clocks SPI1/2/3 from PLL3P at 2 x SCK and uses divider 2, so any
// whole MHz is possible, not just 137.5 MHz (PLL1Q, the default) / 2^n.

#include <Arduino.h>
#include <SPI.h>

#define DEBUG

//
// AU IS WIRED TO SPI1 (Zio connector CN7, "SPI_A")
//
//    • cs   = A2  -> PD14 (D10, GPIO, driven by this sketch)
//    • sck  = C45 -> PA5  (D13, SPI1_SCK)
//    • miso = A9  -> PA6  (D12, SPI1_MISO)
//    • mosi = A6  -> PB5  (D11, SPI1_MOSI; default solder bridges)
//    • drq  = A8  -> PD15 (D9, GPIO input)
//    • GND  -> GND
//
constexpr uint32_t PIN_AU_CS = PD14;
constexpr uint32_t PIN_AU_DRQ = PD15;
static SPIClass spiAu(PB5, PA6, PA5); // MOSI, MISO, SCK (CS is a GPIO)

// SCK at startup. 60 MHz is the highest rate that worked with the Teensy,
// 80 MHz failed; the timing analysis puts the MISO limit at ~79 MHz.
constexpr uint32_t START_SCK_MHZ = 88;
// The SPI kernel clock is 2 x SCK. Check the H723 datasheet (DS13313) for the
// highest SPI123 kernel clock and SCK before raising this.
constexpr uint32_t MAX_SCK_MHZ = 100;

static uint32_t sck_mhz = 0;

const char* tqbf =
"the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n\
the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n";

static uint8_t txbuf[256];
static uint8_t xfer[256]; // transferred in place: holds MOSI data before, MISO data after

static bool set_sck(uint32_t mhz);
static void print_sck();
static void wait_sdata();
static void poll_commands();
#ifdef DEBUG
static void print_hex(uint8_t x);
#endif

void setup()
{
  Serial.begin(115200);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(PIN_AU_DRQ, INPUT_PULLDOWN); // idle (waiting) when the Au is not connected
  pinMode(PIN_AU_CS, OUTPUT);
  digitalWrite(PIN_AU_CS, HIGH);
  Serial.println("Nucleo_SPI: AU on SPI1");
  if (!set_sck(START_SCK_MHZ)) {
    Serial.println("SCK setup failed");
  }
}

void loop()
{
  // wait for data ready from the Au
  wait_sdata();
  size_t count = strlen(tqbf);
  memset(txbuf, 0xff, sizeof(txbuf));
  memcpy(txbuf, tqbf, count);
  memcpy(xfer, txbuf, count);
#ifdef DEBUG
  // show transmit buffer
  Serial.print("TX: ");
  for (size_t i = 0; i < count; i++) {
    print_hex(txbuf[i]);
  }
  Serial.println();
#endif
  spiAu.beginTransaction(SPISettings(sck_mhz * 1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(PIN_AU_CS, LOW);
  auto st = micros();
  spiAu.transfer(xfer, count);
  auto et = micros();
  digitalWrite(PIN_AU_CS, HIGH);
  spiAu.endTransaction();
  digitalToggle(LED_GREEN);
#ifdef DEBUG
  // show received data
  Serial.print("RX: ");
  for (size_t i = 0; i < count; i++) {
    print_hex(xfer[i]);
  }
  Serial.println();
#endif
  auto tt = et - st;
  Serial.println("Elapsed: " + String(tt) + " micros, per byte: " + String((float)tt / (float)count, 3) + " micros");
}

// Clock SPI1/2/3 from PLL3P = 2 x mhz and (re)start SPI1, which then uses
// divider 2. PLL3: HSE 8 MHz (from the ST-LINK) / M 4 = 2 MHz reference,
// VCO = 2 MHz x N (kept at 400 MHz or more, well inside the wide VCO range),
// PLL3P = VCO / P.
static bool set_sck(uint32_t mhz)
{
  if (mhz < 2 || mhz > MAX_SCK_MHZ) {
    Serial.println("SCK must be 2.." + String(MAX_SCK_MHZ) + " MHz");
    return false;
  }
  uint32_t p = (200 + mhz - 1) / mhz; // smallest P with VCO = 2 * mhz * P >= 400 MHz
  uint32_t n = mhz * p;               // VCO = 2 MHz * N

  static bool begun = false;
  if (begun) {
    spiAu.end(); // the kernel clock may only change while SPI1 is off
  }

  RCC_PeriphCLKInitTypeDef clk = {};
  clk.PeriphClockSelection = RCC_PERIPHCLK_SPI123;
  clk.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL3;
  clk.PLL3.PLL3M = 4;
  clk.PLL3.PLL3N = n;
  clk.PLL3.PLL3P = p;
  clk.PLL3.PLL3Q = 2; // Q and R outputs are not used
  clk.PLL3.PLL3R = 2;
  clk.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_1; // 2..4 MHz reference
  clk.PLL3.PLL3VCOSEL = RCC_PLL3VCOWIDE;
  clk.PLL3.PLL3FRACN = 0;
  bool ok = HAL_RCCEx_PeriphCLKConfig(&clk) == HAL_OK;

  sck_mhz = mhz;
  spiAu.begin();
  begun = true;
  // begin() and beginTransaction() choose the SPI divider from the new kernel clock
  spiAu.beginTransaction(SPISettings(sck_mhz * 1000000, MSBFIRST, SPI_MODE1));
  spiAu.endTransaction();
  print_sck();
  return ok;
}

// print the current SCK rate
static void print_sck()
{
  uint32_t kernel = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123);
  uint32_t div = 2u << ((SPI1->CFG1 & SPI_CFG1_MBR) >> SPI_CFG1_MBR_Pos);
  Serial.println("SCK: requested " + String(sck_mhz) + " MHz, kernel clock " + String(kernel / 1e6, 3) + " MHz / " + String(div) + " = " + String(kernel / div / 1e6, 3) + " MHz");
}

// check commands entered on serial port:
// fxx = set new SCK frequency in MHz: f50, f60, f70 etc..
// ? = print current SCK rate
static void poll_commands()
{
  static char line[16];
  static size_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }
    line[len] = 0;
    if (line[0] == 'f') {
      set_sck(strtoul(line + 1, nullptr, 10));
    }
    else if (line[0] == '?') {
      print_sck();
    }
    len = 0;
  }
}

// wait for the DRQ line from the AU
static void wait_sdata()
{
  Serial.println("Waiting for AU data ready");
  digitalWrite(LED_YELLOW, HIGH);
  while (digitalRead(PIN_AU_DRQ) == LOW) {
    poll_commands();
  }
  digitalWrite(LED_YELLOW, LOW);
  Serial.println("AU data ready");
}

#ifdef DEBUG
static void print_hex(uint8_t x)
{
  if (x < 16) {
    Serial.print('0');
  }
  Serial.print(x, HEX);
}
#endif
