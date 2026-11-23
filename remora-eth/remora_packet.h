/*
 * remora_packet.h — RasPiCNC packet layout, protocol version 2 (128 bytes).
 *
 * Host side copy of the layout in remora-core/data.h + configuration.h.
 * The same file is used by linuxcnc-remora-spi/ and remora-eth/ (keep the two
 * copies identical: tests/check_protocol.sh compares them and checks the
 * offsets against the firmware headers).
 *
 * Host -> board                       Board -> host
 *   0   header        u32               0   header        u32
 *   4   jointFreqCmd  i32[8]            4   jointFeedback i32[8]
 *  36   setPoint      f32[16]          36   processVar    f32[12]
 * 100   outputs       u32              84   encoderCount  i32[8]
 * 104   jointEnable   u8              116   inputs        u32
 * 105   flags         u8              120   seq           u16 (echo)
 * 106   seq           u16             122   indexLatched  u8
 * 108   indexEnable   u8              123   status        u8
 * 109   spare         15 B            124   crc32         u32
 * 124   crc32         u32
 *
 * CRC-32 is the IEEE/zlib CRC (reflected 0xEDB88320, init and final XOR
 * 0xFFFFFFFF) over bytes 0..123.
 */

#ifndef REMORA_PACKET_H
#define REMORA_PACKET_H

#include <stdint.h>
#include <stddef.h>

#define REMORA_PROTOCOL_VERSION 2

#define JOINTS              8       // stepgen joints
#define VARIABLES           16      // host -> board set points
#define PROCESS_VARIABLES   12      // board -> host process variables
#define ENCODERS            8       // int32 encoder count slots
#define DIGITAL_OUTPUTS     32
#define DIGITAL_INPUTS      32

#define PACKET_SIZE         128
#define PACKET_CRC_OFFSET   (PACKET_SIZE - 4)

// Headers (differ from the 64-byte protocol so mismatched builds are rejected)
#define PRU_READ            0x72643032  // "rd02" host -> board: request data
#define PRU_WRITE           0x77723032  // "wr02" host -> board: new command data
#define PRU_DATA            0x64743032  // "dt02" board -> host: data
#define PRU_ACKNOWLEDGE     0x616b3032  // "ak02" board -> host: write acknowledged (Ethernet)

// Host -> board flags
#define FLAG_HOST_ENABLE    0x01        // outputs may leave their safe state

#pragma pack(push, 1)

typedef union
{
  uint8_t buffer[PACKET_SIZE];
  struct
  {
    int32_t  header;
    int32_t  jointFreqCmd[JOINTS];
    float    setPoint[VARIABLES];
    uint32_t outputs;
    uint8_t  jointEnable;
    uint8_t  flags;
    uint16_t seq;
    uint8_t  indexEnable;
    uint8_t  spare[15];
    uint32_t crc;
  };
} hostPacket_t;     // host -> board

typedef union
{
  uint8_t buffer[PACKET_SIZE];
  struct
  {
    int32_t  header;
    int32_t  jointFeedback[JOINTS];
    float    processVariable[PROCESS_VARIABLES];
    int32_t  encoderCount[ENCODERS];
    uint32_t inputs;
    uint16_t seq;
    uint8_t  indexLatched;
    uint8_t  status;
    uint32_t crc;
  };
} boardPacket_t;    // board -> host

#pragma pack(pop)

_Static_assert(sizeof(hostPacket_t) == PACKET_SIZE, "host packet size");
_Static_assert(sizeof(boardPacket_t) == PACKET_SIZE, "board packet size");
_Static_assert(offsetof(hostPacket_t, setPoint) == 36, "host setPoint offset");
_Static_assert(offsetof(hostPacket_t, outputs) == 100, "host outputs offset");
_Static_assert(offsetof(hostPacket_t, flags) == 105, "host flags offset");
_Static_assert(offsetof(hostPacket_t, seq) == 106, "host seq offset");
_Static_assert(offsetof(hostPacket_t, indexEnable) == 108, "host indexEnable offset");
_Static_assert(offsetof(hostPacket_t, crc) == PACKET_CRC_OFFSET, "host crc offset");
_Static_assert(offsetof(boardPacket_t, processVariable) == 36, "board processVariable offset");
_Static_assert(offsetof(boardPacket_t, encoderCount) == 84, "board encoderCount offset");
_Static_assert(offsetof(boardPacket_t, inputs) == 116, "board inputs offset");
_Static_assert(offsetof(boardPacket_t, seq) == 120, "board seq offset");
_Static_assert(offsetof(boardPacket_t, indexLatched) == 122, "board indexLatched offset");
_Static_assert(offsetof(boardPacket_t, status) == 123, "board status offset");
_Static_assert(offsetof(boardPacket_t, crc) == PACKET_CRC_OFFSET, "board crc offset");

// Bitwise CRC-32: 128 bytes per call, a few µs on a Pi — no table needed.
static inline uint32_t remora_crc32(const uint8_t* data, size_t len)
{
    uint32_t c = 0xFFFFFFFFu;
    size_t i;
    int k;
    for (i = 0; i < len; i++) {
        c ^= data[i];
        for (k = 0; k < 8; k++) {
            c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
    }
    return c ^ 0xFFFFFFFFu;
}

static inline void remora_packet_seal(uint8_t* packet)
{
    uint32_t crc = remora_crc32(packet, PACKET_CRC_OFFSET);
    packet[PACKET_CRC_OFFSET]     = (uint8_t)(crc);
    packet[PACKET_CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
    packet[PACKET_CRC_OFFSET + 2] = (uint8_t)(crc >> 16);
    packet[PACKET_CRC_OFFSET + 3] = (uint8_t)(crc >> 24);
}

static inline int remora_packet_valid(const uint8_t* packet)
{
    uint32_t stored = (uint32_t)packet[PACKET_CRC_OFFSET]
                    | ((uint32_t)packet[PACKET_CRC_OFFSET + 1] << 8)
                    | ((uint32_t)packet[PACKET_CRC_OFFSET + 2] << 16)
                    | ((uint32_t)packet[PACKET_CRC_OFFSET + 3] << 24);
    return stored == remora_crc32(packet, PACKET_CRC_OFFSET);
}

#endif
