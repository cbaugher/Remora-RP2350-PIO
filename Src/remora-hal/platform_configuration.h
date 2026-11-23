#pragma once
#include <cstdint>
#include "pico.h"   // PICO_FLASH_SIZE_BYTES from the board header

// RP2350 flash layout.  Flash is XIP-mapped at 0x10000000 at runtime.
// flash_range_erase() / flash_range_program() take a byte *offset* from the
// start of flash (not the XIP mapped address).
//
// The top 32 KB of flash is reserved for the JSON config:
//   [top - 32 KB, top - 16 KB)  JSON_UPLOAD staging area   (16 KB, TFTP)
//   [top - 16 KB, top)          JSON_STORAGE active config  (16 KB)
//
// The flash size comes from the board header selected by the board profile
// (PICO_FLASH_SIZE_BYTES): 4 MB on the Waveshare RP2350-Plus, 2 MB in-package
// on the RP2354B used by the RasPiCNC boards.  The linker script also uses
// PICO_FLASH_SIZE_BYTES, so a firmware image that grows into the config area
// is caught at link time by the flash-size check in CMakeLists.txt.

#ifndef PICO_FLASH_SIZE_BYTES
#error "PICO_FLASH_SIZE_BYTES must be set by the board header"
#endif

namespace Platform_Config {

    constexpr uint32_t FLASH_XIP_BASE    = 0x10000000u;
    constexpr uint32_t FLASH_TOTAL_BYTES = PICO_FLASH_SIZE_BYTES;
    constexpr uint32_t CONFIG_AREA_BYTES = 32768u;

    static_assert(FLASH_TOTAL_BYTES >= 1024u * 1024u, "unexpected flash size");

    // Byte offsets from start of flash (used with flash_range_erase/program)
    constexpr uint32_t JSON_UPLOAD_OFFSET  = FLASH_TOTAL_BYTES - CONFIG_AREA_BYTES;
    constexpr uint32_t JSON_STORAGE_OFFSET = FLASH_TOTAL_BYTES - 16384u;

    // XIP-mapped addresses for reading via pointer dereference
    constexpr uintptr_t JSON_upload_start_address  = FLASH_XIP_BASE + JSON_UPLOAD_OFFSET;
    constexpr uintptr_t JSON_upload_end_address    = JSON_upload_start_address  + 16384u;
    constexpr uintptr_t JSON_storage_start_address = FLASH_XIP_BASE + JSON_STORAGE_OFFSET;
    constexpr uintptr_t JSON_storage_end_address   = JSON_storage_start_address + 16384u;

    // 4 KB page indices (used by mass_erase_flash_sector)
    constexpr uint32_t JSON_Config_Upload_Sector  = JSON_UPLOAD_OFFSET  / 4096u;
    constexpr uint32_t JSON_Config_Storage_Sector = JSON_STORAGE_OFFSET / 4096u;

} // namespace Platform_Config
