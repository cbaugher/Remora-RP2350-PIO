# Waveshare RP2350-Plus (4 MB) development board — the original port target.
# Builds three firmware files: SPI with SD-card config, SPI with built-in/flash
# config (no SD card), and Ethernet (W5500 module on flying wires).

set(REMORA_PICO_BOARD waveshare_rp2350_plus_4mb)
set(REMORA_STATUS_LED_GPIO 25)

# SPI slave to the Raspberry Pi (from the Pi's point of view)
set(REMORA_SPI_MOSI_GPIO 4)
set(REMORA_SPI_MISO_GPIO 3)
set(REMORA_SPI_CLK_GPIO  2)
set(REMORA_SPI_CS_GPIO   5)

# W5500 (RP2350 is SPI master)
set(REMORA_W5500_MOSI_GPIO 3)
set(REMORA_W5500_MISO_GPIO 4)
set(REMORA_W5500_CLK_GPIO  2)
set(REMORA_W5500_CS_GPIO   5)
set(REMORA_W5500_RST_GPIO  6)
set(REMORA_W5500_SPI_HZ    4000000)   # flying wires — keep it slow

# Firmware files: <name>:<comms>:<config source>
#   comms  = SPI | ETH
#   config = SD | FLASH
set(REMORA_FIRMWARES
    "remora_rp2350_spi:SPI:SD"
    "remora_rp2350_spi_builtin:SPI:FLASH"
    "remora_rp2350_eth:ETH:FLASH"
)
