# RasPiCNC RP23-PP2-E Ethernet board (rev 2) — open-source SmoothStepper
# alternative.  RP2354B, 2 MB in-package flash, WIZ850io (W5500) on SPI0.
# Config lives in flash (TFTP upload or config UF2); the default is
# boards/RP23-PP2-E/config.txt, compiled in.

set(REMORA_PICO_BOARD raspicnc_rp2354b)
set(REMORA_STATUS_LED_GPIO -1)

# W5500 on SPI0 (RP2350 is master)
set(REMORA_W5500_MOSI_GPIO 19)
set(REMORA_W5500_MISO_GPIO 16)
set(REMORA_W5500_CLK_GPIO  18)
set(REMORA_W5500_CS_GPIO   17)
set(REMORA_W5500_RST_GPIO  13)
# 25 MHz (150 MHz / 6).  W5500 is rated well above this on a short PCB run;
# drop to 12500000 if the link shows CRC errors.
set(REMORA_W5500_SPI_HZ    25000000)

set(REMORA_FIRMWARES
    "remora_rp23_pp2_e:ETH:FLASH"
)
