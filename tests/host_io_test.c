// Unit test for remora_io.h (LinuxCNC side): packet build/check, encoder
// unwrapping and the index-enable handshake.  Uses a tiny HAL stub.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "hal_stub.h"
#include "remora_io.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

static void board_reply(boardPacket_t *rx, const int32_t counts[ENCODERS], uint8_t latched, uint16_t seq)
{
    memset(rx, 0, sizeof *rx);
    rx->header = PRU_DATA;
    for (int i = 0; i < ENCODERS; i++) rx->encoderCount[i] = counts[i];
    rx->indexLatched = latched;
    rx->inputs = 0x80000001u;
    rx->seq = seq;
    remora_packet_seal(rx->buffer);
}

int main(void)
{
    remora_io_t io;
    hostPacket_t tx;
    boardPacket_t rx;
    int32_t counts[ENCODERS] = {0};

    CHECK(remora_io_export(&io, 1, "remora") == 0);
    io.enc_scale[0] = 4.0;

    // Build: flags, index arm bits, seq, CRC
    *io.board_enable = 1;
    *io.enc_index_enable[0] = 1;
    *io.outputs[31] = 1;
    *io.setPoint[15] = 42.5;
    remora_io_build(&io, &tx, PRU_WRITE);
    CHECK(tx.flags == FLAG_HOST_ENABLE);
    CHECK(tx.indexEnable == 0x01);
    CHECK(tx.outputs == 0x80000000u);
    CHECK(tx.setPoint[15] == 42.5f);
    CHECK(tx.seq == 1);
    CHECK(remora_packet_valid(tx.buffer));
    tx.buffer[50] ^= 1;
    CHECK(!remora_packet_valid(tx.buffer));

    // Check: header, CRC and seq echo
    counts[0] = 1000;
    board_reply(&rx, counts, 0, 1);
    CHECK(remora_io_check(&io, &rx, PRU_DATA, 1, 1));
    CHECK(!remora_io_check(&io, &rx, PRU_ACKNOWLEDGE, 1, 1));
    CHECK(!remora_io_check(&io, &rx, PRU_DATA, 2, 1));
    rx.buffer[10] ^= 0x40;
    CHECK(!remora_io_check(&io, &rx, PRU_DATA, 1, 1));
    CHECK(io.crcErrors == 2 && io.seqErrors == 1);

    // First packet: position = count / scale, inputs decoded
    board_reply(&rx, counts, 0, 1);
    remora_io_apply(&io, &rx, 1000000);
    CHECK(*io.enc_position[0] == 250.0);
    CHECK(*io.inputs[0] == 1 && *io.inputs[31] == 1 && *io.inputs[1] == 0);
    CHECK(*io.inputs[1 + DIGITAL_INPUTS] == 1);

    // Movement + velocity
    counts[0] = 1400;
    board_reply(&rx, counts, 0, 2);
    remora_io_apply(&io, &rx, 1000000);
    CHECK(*io.enc_position[0] == 350.0);
    CHECK(*io.enc_velocity[0] == 100000.0);   // 100 units in 1 ms

    // Index: board re-zeroes and sets the latched bit while armed
    counts[0] = 3;
    board_reply(&rx, counts, 0x01, 3);
    remora_io_apply(&io, &rx, 1000000);
    CHECK(*io.enc_index_enable[0] == 0);       // driver clears index-enable
    CHECK(*io.enc_position[0] == 0.75);        // 3 counts after the index
    // Latched bit still set in the next packet (board has not seen the disarm yet): ignored
    counts[0] = 7;
    board_reply(&rx, counts, 0x01, 4);
    remora_io_apply(&io, &rx, 1000000);
    CHECK(*io.enc_position[0] == 1.75);

    // 32-bit wrap is unwrapped to 64 bits
    io.enc_scale[1] = 1.0;
    counts[1] = 2147483600;
    board_reply(&rx, counts, 0, 5);
    remora_io_apply(&io, &rx, 1000000);
    double p0 = *io.enc_position[1];
    counts[1] = (int32_t)(2147483600u + 100u);   // wraps negative
    board_reply(&rx, counts, 0, 6);
    remora_io_apply(&io, &rx, 1000000);
    CHECK(*io.enc_position[1] - p0 == 100.0);
    CHECK(*io.enc_count[1] < 0);

    if (failures) { printf("%d failure(s)\n", failures); return 1; }
    printf("OK: host io tests passed\n");
    return 0;
}
