# Remora packet protocol, version 2 (RasPiCNC)

128 bytes each way, the same over SPI and UDP.  Not compatible with stock
Remora (64 bytes); the headers changed so a mismatched firmware/component
pair is rejected instead of misreading data.

Definitions: `Src/remora-core/data.h` + `configuration.h` (firmware),
`linuxcnc-remora-spi/remora_packet.h` (LinuxCNC, same file in `remora-eth/`).
`tests/check_protocol.sh` checks that they agree.

## Layout

| Offset | Host → board | Offset | Board → host |
| --- | --- | --- | --- |
| 0 | header u32 | 0 | header u32 |
| 4 | jointFreqCmd i32[8] | 4 | jointFeedback i32[8] |
| 36 | setPoint f32[16] | 36 | processVariable f32[12] |
| 100 | outputs u32 | 84 | encoderCount i32[8] |
| 104 | jointEnable u8 | 116 | inputs u32 |
| 105 | flags u8 | 120 | seq u16 (echo) |
| 106 | seq u16 | 122 | indexLatched u8 |
| 108 | indexEnable u8 | 123 | status u8 |
| 109 | spare 15 B | | |
| 124 | crc32 u32 | 124 | crc32 u32 |

Headers: `rd02` (0x72643032) read request, `wr02` (0x77723032) write,
`dt02` (0x64743032) board data, `ak02` (0x616b3032) write acknowledge
(Ethernet only).  CRC-32 is the zlib/IEEE CRC over bytes 0–123.

## Behaviour

- **Integrity.** The board ignores packets with a wrong header or CRC; only
  valid packets feed its comms watchdog.  The host rejects bad replies and
  drops `SPI-status`/`status` only after `max_bad_packets` (default 3) in a row.
- **Sequence.** The host increments `seq` on every packet.  The board echoes
  the last valid `seq`.  The Ethernet component uses the echo to discard late
  replies; on SPI the reply is prepared before the request arrives, so the
  echo lags and is informational.
- **Safe state.** Outputs are safe unless the board has had a valid packet
  within 50 ms (`Config::commsTimeoutMs`) *and* the host sets `flags` bit 0 (`remora.board-enable`).
  Safe means: PWM at each module's `"Safe Duty"` (50% for the RP23-SV-P axis
  outputs = 0 V), digital outputs at their logical off state, stepgens and
  sigma-delta outputs off, `Output Enable` pins disabled.
- **Encoders.** `encoderCount[i]` is the live signed 32-bit count, never
  frozen.  For index homing the host sets `indexEnable` bit i; on the next
  index pulse the board re-zeroes the count at the index and sets
  `indexLatched` bit i in the same packet.  The host then clears its
  `index-enable` pin, and the board clears `indexLatched` once it sees the
  arm bit cleared.
- **Status.** `status` is the board's status byte (`remoraStatus.h`):
  bit 7 fatal, bits 6–4 source, bits 3–0 code.  7 = running the compiled-in
  default config.

## LinuxCNC pins added in v2

`remora.board-enable` (in), `remora.board-status`, `remora.crc-errors`,
`remora.seq-errors`, `remora.bad-packets`, `remora.SP.0-15`, `remora.PV.0-11`,
`remora.output.00-31`, `remora.input.00-31(.not)`, and per encoder slot
`remora.encoder.N.count/position/velocity/index-enable` + param `scale`.
