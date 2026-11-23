// Prints the LinuxCNC-side packet layout and CRC of the same test vector.
#include <stdio.h>
#include <stddef.h>
#include "remora_packet.h"

int main(void)
{
    printf("rx %zu setPoint %zu outputs %zu jointEnable %zu flags %zu seq %zu indexEnable %zu crc %zu\n",
           sizeof(hostPacket_t), offsetof(hostPacket_t, setPoint), offsetof(hostPacket_t, outputs),
           offsetof(hostPacket_t, jointEnable), offsetof(hostPacket_t, flags), offsetof(hostPacket_t, seq),
           offsetof(hostPacket_t, indexEnable), offsetof(hostPacket_t, crc));
    printf("tx %zu processVariable %zu encoderCount %zu inputs %zu seq %zu indexLatched %zu status %zu crc %zu\n",
           sizeof(boardPacket_t), offsetof(boardPacket_t, processVariable), offsetof(boardPacket_t, encoderCount),
           offsetof(boardPacket_t, inputs), offsetof(boardPacket_t, seq), offsetof(boardPacket_t, indexLatched),
           offsetof(boardPacket_t, status), offsetof(boardPacket_t, crc));
    printf("headers %08x %08x %08x %08x\n", PRU_READ, PRU_WRITE, PRU_DATA, PRU_ACKNOWLEDGE);

    uint8_t v[124];
    for (int i = 0; i < 124; i++) v[i] = (uint8_t)(i * 7 + 3);
    printf("crc %08x\n", (unsigned)remora_crc32(v, sizeof v));
    return 0;
}
