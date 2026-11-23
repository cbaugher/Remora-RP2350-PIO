// Prints the firmware packet layout and CRC of a test vector.
#include <cstdio>
#include <cstddef>
#include "remora-core/data.h"

volatile txData_t txData;
volatile rxData_t rxData;

int main()
{
    printf("rx %zu setPoint %zu outputs %zu jointEnable %zu flags %zu seq %zu indexEnable %zu crc %zu\n",
           sizeof(rxData_t), offsetof(rxData_t, setPoint), offsetof(rxData_t, outputs),
           offsetof(rxData_t, jointEnable), offsetof(rxData_t, flags), offsetof(rxData_t, seq),
           offsetof(rxData_t, indexEnable), offsetof(rxData_t, crc));
    printf("tx %zu processVariable %zu encoderCount %zu inputs %zu seq %zu indexLatched %zu status %zu crc %zu\n",
           sizeof(txData_t), offsetof(txData_t, processVariable), offsetof(txData_t, encoderCount),
           offsetof(txData_t, inputs), offsetof(txData_t, seq), offsetof(txData_t, indexLatched),
           offsetof(txData_t, status), offsetof(txData_t, crc));
    printf("headers %08x %08x %08x %08x\n", (unsigned)Config::pruRead, (unsigned)Config::pruWrite,
           (unsigned)Config::pruData, (unsigned)Config::pruAcknowledge);

    uint8_t v[124];
    for (int i = 0; i < 124; i++) v[i] = (uint8_t)(i * 7 + 3);
    printf("crc %08x\n", (unsigned)packetCrc32(v, sizeof v));
    return 0;
}
