# RasPiCNC RP23-ST-P stepper board (schematic 2026-12-01, PCB not yet routed).
# RP2354B, 2 MB in-package flash, SPI slave to the Raspberry Pi (PIO SPI),
# no SD card, no status LED.  Config lives in flash; the default is
# boards/RP23-ST-P/config.txt, compiled in.
# GP2 = drive-enable interlock (same as the RP23-SV-P); STEP_B moved GP2 -> GP28
# (2026-12-11, PCB change).

set(REMORA_PICO_BOARD raspicnc_rp2354b)
set(REMORA_STATUS_LED_GPIO -1)

# Same PIO SPI pin assignment as the RP23-SV-P.
# TO CONFIRM against the ST-P schematic: the review's GPIO table lists
# GPIO16 = MOSI and GPIO19 = MISO; if that is the board, swap these two.
set(REMORA_SPI_MOSI_GPIO 19)   # Pi MOSI (GPIO10) -> RP2350 GP19
set(REMORA_SPI_MISO_GPIO 16)   # RP2350 GP16 -> Pi MISO (GPIO9)
set(REMORA_SPI_CLK_GPIO  18)   # Pi SCLK (GPIO11)
set(REMORA_SPI_CS_GPIO   17)   # Pi CE0 (GPIO8)

set(REMORA_FIRMWARES
    "remora_rp23_st_p:SPI:FLASH"
)
