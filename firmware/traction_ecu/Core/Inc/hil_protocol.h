#ifndef HIL_PROTOCOL_H
#define HIL_PROTOCOL_H

#include "ecu_types.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HIL_PROTOCOL_VERSION 1U
#define HIL_MAX_PAYLOAD 64U
#define HIL_MAX_FRAME_SIZE (HIL_MAX_PAYLOAD + 8U)

typedef enum
{
  HIL_MSG_PLANT_STATE = 0x01U,
  HIL_MSG_EVENT = 0x02U,
  HIL_MSG_ACTUATOR_COMMAND = 0x81U,
  HIL_MSG_DIAGNOSTICS = 0x82U,
  HIL_MSG_TIMING = 0x83U,
  HIL_MSG_RUNTIME = 0x84U,
  HIL_MSG_EXEC = 0x85U,
  HIL_MSG_EXEC_COUNTERS = 0x86U,
  HIL_MSG_CRASH = 0x87U,           /* EXTRA: airbag status */
  HIL_MSG_CRASH_TASK = 0x88U       /* EXTRA: tCrash measurements */
} HilMessageType;

typedef struct
{
  uint8_t type;
  uint8_t sequence;
  uint8_t length;
  uint8_t payload[HIL_MAX_PAYLOAD];
} HilMessage;

typedef struct
{
  uint8_t state;
  uint8_t header[4];
  uint8_t header_index;
  uint8_t payload_index;
  uint8_t crc_bytes[2];
  HilMessage message;
} HilParser;

void HilProtocol_ParserInit(HilParser *parser);
bool HilProtocol_ParseByte(HilParser *parser, uint8_t byte, HilMessage *message);
size_t HilProtocol_Encode(const HilMessage *message, uint8_t *destination,
                          size_t capacity);
bool HilProtocol_DecodePlantState(const HilMessage *message,
                                  EcuPlantState *state);
void HilProtocol_MakeActuator(const EcuControlOutput *control,
                              uint32_t system_flags, uint8_t sequence,
                              HilMessage *message);
uint16_t HilProtocol_Crc16(const uint8_t *data, size_t length);

#endif
