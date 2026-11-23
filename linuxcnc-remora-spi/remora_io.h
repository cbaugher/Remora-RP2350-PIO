/*
 * remora_io.h — HAL pins and packet handling shared by remora-spi and
 * remora-eth-3.0 (protocol v2).  The same file is in linuxcnc-remora-spi/ and
 * remora-eth/; keep the copies identical (tests/check_protocol.sh).
 *
 * Pins (prefix "remora"):
 *   board-enable          bit in   outputs may leave the board's safe state;
 *                                  connect to motion.motion-enabled (or similar)
 *   board-status          s32 out  status byte from the board (0 = OK)
 *   crc-errors            s32 out  board packets rejected (header/CRC), total
 *   seq-errors            s32 out  board replies with an unexpected seq, total
 *   SP.N  (0..15)         float in set points
 *   PV.N  (0..11)         float out process variables
 *   output.NN (0..31)     bit in
 *   input.NN, input.NN.not (0..31)  bit out
 *   encoder.N.count       s32 out  raw count (wraps at 32 bits)
 *   encoder.N.position    float out count / scale, unwrapped to 64 bits
 *   encoder.N.velocity    float out position units per second
 *   encoder.N.index-enable bit io  set to arm; cleared by the driver when the
 *                                  board has re-zeroed the count at the index
 *   encoder.N.scale       float param counts per position unit (default 1)
 */

#ifndef REMORA_IO_H
#define REMORA_IO_H

#include "remora_packet.h"

typedef struct {
    hal_bit_t   *board_enable;
    hal_s32_t   *board_status;
    hal_s32_t   *crc_errors;
    hal_s32_t   *seq_errors;

    hal_float_t *setPoint[VARIABLES];
    hal_float_t *processVariable[PROCESS_VARIABLES];
    hal_bit_t   *outputs[DIGITAL_OUTPUTS];
    hal_bit_t   *inputs[DIGITAL_INPUTS * 2];

    hal_s32_t   *enc_count[ENCODERS];
    hal_float_t *enc_position[ENCODERS];
    hal_float_t *enc_velocity[ENCODERS];
    hal_bit_t   *enc_index_enable[ENCODERS];
    hal_float_t  enc_scale[ENCODERS];

    int64_t      enc_accum[ENCODERS];
    int32_t      enc_last[ENCODERS];
    int          enc_valid;              // enc_last holds a real reading

    uint16_t     seq;                    // seq of the last packet sent
    uint32_t     crcErrors;
    uint32_t     seqErrors;
} remora_io_t;

static int remora_io_export(remora_io_t *io, int comp_id, const char *prefix)
{
    int n, r;

    if ((r = hal_pin_bit_newf(HAL_IN, &io->board_enable, comp_id, "%s.board-enable", prefix))) return r;
    if ((r = hal_pin_s32_newf(HAL_OUT, &io->board_status, comp_id, "%s.board-status", prefix))) return r;
    if ((r = hal_pin_s32_newf(HAL_OUT, &io->crc_errors, comp_id, "%s.crc-errors", prefix))) return r;
    if ((r = hal_pin_s32_newf(HAL_OUT, &io->seq_errors, comp_id, "%s.seq-errors", prefix))) return r;

    for (n = 0; n < VARIABLES; n++) {
        if ((r = hal_pin_float_newf(HAL_IN, &io->setPoint[n], comp_id, "%s.SP.%d", prefix, n))) return r;
        *io->setPoint[n] = 0.0;
    }
    for (n = 0; n < PROCESS_VARIABLES; n++) {
        if ((r = hal_pin_float_newf(HAL_OUT, &io->processVariable[n], comp_id, "%s.PV.%d", prefix, n))) return r;
        *io->processVariable[n] = 0.0;
    }
    for (n = 0; n < DIGITAL_OUTPUTS; n++) {
        if ((r = hal_pin_bit_newf(HAL_IN, &io->outputs[n], comp_id, "%s.output.%02d", prefix, n))) return r;
        *io->outputs[n] = 0;
    }
    for (n = 0; n < DIGITAL_INPUTS; n++) {
        if ((r = hal_pin_bit_newf(HAL_OUT, &io->inputs[n], comp_id, "%s.input.%02d", prefix, n))) return r;
        *io->inputs[n] = 0;
        if ((r = hal_pin_bit_newf(HAL_OUT, &io->inputs[n + DIGITAL_INPUTS], comp_id, "%s.input.%02d.not", prefix, n))) return r;
        *io->inputs[n + DIGITAL_INPUTS] = 1;
    }
    for (n = 0; n < ENCODERS; n++) {
        if ((r = hal_pin_s32_newf(HAL_OUT, &io->enc_count[n], comp_id, "%s.encoder.%d.count", prefix, n))) return r;
        if ((r = hal_pin_float_newf(HAL_OUT, &io->enc_position[n], comp_id, "%s.encoder.%d.position", prefix, n))) return r;
        if ((r = hal_pin_float_newf(HAL_OUT, &io->enc_velocity[n], comp_id, "%s.encoder.%d.velocity", prefix, n))) return r;
        if ((r = hal_pin_bit_newf(HAL_IO, &io->enc_index_enable[n], comp_id, "%s.encoder.%d.index-enable", prefix, n))) return r;
        if ((r = hal_param_float_newf(HAL_RW, &io->enc_scale[n], comp_id, "%s.encoder.%d.scale", prefix, n))) return r;
        *io->enc_count[n] = 0;
        *io->enc_position[n] = 0.0;
        *io->enc_velocity[n] = 0.0;
        *io->enc_index_enable[n] = 0;
        io->enc_scale[n] = 1.0;
        io->enc_accum[n] = 0;
        io->enc_last[n] = 0;
    }
    io->enc_valid = 0;
    io->seq = 0;
    io->crcErrors = 0;
    io->seqErrors = 0;
    *io->board_status = 0;
    *io->crc_errors = 0;
    *io->seq_errors = 0;
    return 0;
}

// Fill the non-joint fields of a host packet, bump seq and seal it.
// (Joint fields are filled by the caller.)
static void remora_io_build(remora_io_t *io, hostPacket_t *tx, uint32_t header)
{
    int i;
    uint32_t outputs = 0;
    uint8_t indexEnable = 0;

    tx->header = (int32_t)header;

    for (i = 0; i < VARIABLES; i++) {
        tx->setPoint[i] = (float)*io->setPoint[i];
    }
    for (i = 0; i < DIGITAL_OUTPUTS; i++) {
        if (*io->outputs[i]) outputs |= (1u << i);
    }
    tx->outputs = outputs;

    for (i = 0; i < ENCODERS; i++) {
        if (*io->enc_index_enable[i]) indexEnable |= (uint8_t)(1u << i);
    }
    tx->indexEnable = indexEnable;
    tx->flags = *io->board_enable ? FLAG_HOST_ENABLE : 0;

    io->seq++;
    tx->seq = io->seq;
    memset(tx->spare, 0, sizeof(tx->spare));
    remora_packet_seal(tx->buffer);
}

// Check a board packet: header, CRC and (optionally) the echoed seq.
// Returns 1 if the packet may be used.
static int remora_io_check(remora_io_t *io, const boardPacket_t *rx, uint32_t header, uint16_t expectSeq, int checkSeq)
{
    if ((uint32_t)rx->header != header || !remora_packet_valid(rx->buffer)) {
        io->crcErrors++;
        *io->crc_errors = (hal_s32_t)io->crcErrors;
        return 0;
    }
    if (checkSeq && rx->seq != expectSeq) {
        io->seqErrors++;
        *io->seq_errors = (hal_s32_t)io->seqErrors;
        return 0;
    }
    return 1;
}

// Apply a valid board packet to the non-joint HAL pins.
// period_ns: time since the previous update (for encoder velocity).
static void remora_io_apply(remora_io_t *io, const boardPacket_t *rx, long period_ns)
{
    int i;
    double dt = period_ns > 0 ? period_ns * 1e-9 : 1e-3;

    *io->board_status = rx->status;

    for (i = 0; i < PROCESS_VARIABLES; i++) {
        *io->processVariable[i] = rx->processVariable[i];
    }

    for (i = 0; i < DIGITAL_INPUTS; i++) {
        int on = (rx->inputs & (1u << i)) != 0;
        *io->inputs[i] = on;
        *io->inputs[i + DIGITAL_INPUTS] = !on;
    }

    for (i = 0; i < ENCODERS; i++) {
        int32_t raw = rx->encoderCount[i];
        double scale = io->enc_scale[i];
        int32_t delta;

        if (scale > -1e-20 && scale < 1e-20) {
            scale = 1.0;
        }

        if (*io->enc_index_enable[i] && (rx->indexLatched & (1u << i))) {
            // The board re-zeroed this count at the index in this packet.
            io->enc_accum[i] = raw;
            io->enc_last[i] = raw;
            *io->enc_index_enable[i] = 0;
            delta = 0;
        } else if (!io->enc_valid) {
            io->enc_accum[i] = raw;
            io->enc_last[i] = raw;
            delta = 0;
        } else {
            delta = (int32_t)((uint32_t)raw - (uint32_t)io->enc_last[i]);
            io->enc_last[i] = raw;
            io->enc_accum[i] += delta;
        }

        *io->enc_count[i] = raw;
        *io->enc_position[i] = (double)io->enc_accum[i] / scale;
        *io->enc_velocity[i] = ((double)delta / scale) / dt;
    }
    io->enc_valid = 1;
}

#endif
