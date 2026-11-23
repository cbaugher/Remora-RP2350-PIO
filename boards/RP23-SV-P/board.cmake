# RasPiCNC RP23-SV-P servo board (hardware rev 6).
# RP2354B, 2 MB in-package flash, SPI slave to the Raspberry Pi, no SD card,
# no status LED (GP25 is MPG channel A).  Config lives in flash; the default
# is boards/RP23-SV-P/config.txt, compiled in.

set(REMORA_PICO_BOARD raspicnc_rp2354b)
set(REMORA_STATUS_LED_GPIO -1)

set(REMORA_SPI_MOSI_GPIO 19)   # Pi MOSI  -> RP2350 GP19
set(REMORA_SPI_MISO_GPIO 16)   # RP2350 GP16 -> Pi MISO
set(REMORA_SPI_CLK_GPIO  18)
set(REMORA_SPI_CS_GPIO   17)   # Pi CE0

set(REMORA_FIRMWARES
    "remora_rp23_sv_p:SPI:FLASH"
)
