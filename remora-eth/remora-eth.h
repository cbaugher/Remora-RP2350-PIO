#ifndef REMORA_ETH_H
#define REMORA_ETH_H

// Packet layout, headers and CRC shared with the firmware (protocol v2, 128 bytes)
#include "remora_packet.h"

#define BUFFER_SIZE			PACKET_SIZE

#define STEPBIT				22			// bit location in DDS accum
#define STEP_MASK			(1L<<STEPBIT)
#define STEP_OFFSET			(1L<<(STEPBIT-1))

#define PRU_BASEFREQ		40000 		// Base freq of the PRU stepgen in Hz

#endif
