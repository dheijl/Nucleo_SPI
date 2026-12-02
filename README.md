# Nucleo_SPI

The NUCLEO-H723ZG version of [Teensy_SPI](https://github.com/dheijl/Teensy_SPI):
the SPI controller for the Alchitry Au test in
[AlchitryAuTests/nucleo_spi](https://github.com/dheijl/AlchitryAuTests/tree/main/nucleo_spi/sck_sv).
PlatformIO, STM32duino (Arduino) framework. There's no ILI9341 display: all
output goes to the ST-LINK virtual COM port (115200 baud).

It works like Teensy_SPI: wait for DRQ, do one 196-byte SPI mode 1 transfer
sending the "quick brown fox" text, print `TX: <hex>` and `RX: <hex>` lines.
`serial_test.py --nucleo auto` in the Au project checks them.

## Wiring

| Signal | Au Br pin | Nucleo pin | Zio name |
| ------ | --------- | ---------- | -------- |
| cs     | A2        | PD14       | D10      |
| sck    | C45       | PA5        | D13      |
| miso   | A9        | PA6        | D12      |
| mosi   | A6        | PB5        | D11      |
| drq    | A8        | PD15       | D9       |
| GND    | GND       | GND        |          |

## SCK rate

The sketch clocks SPI1 from PLL3 at twice the SCK rate, so any whole MHz from
2 to 100 works (`MAX_SCK_MHZ` in `src/main.cpp`). It starts at 50 MHz
(`START_SCK_MHZ`). To change it while running, send `f<MHz>` plus a newline
on the serial port, for example `f75`. `?` prints the current rate. The
sketch prints the kernel clock and divider it actually got.

## Build and upload

```sh
pio run -t upload        # over the onboard ST-LINK
pio device monitor
```

LEDs: yellow = waiting for DRQ, green toggles after each transfer.
