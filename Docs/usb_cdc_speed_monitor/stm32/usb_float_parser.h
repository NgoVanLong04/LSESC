#ifndef USB_FLOAT_PARSER_H
#define USB_FLOAT_PARSER_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Call from CDC_Receive_FS() with each received USB CDC packet.
 * A command is an ASCII float terminated by LF or CRLF.
 */
void USB_FloatParser_Push(const uint8_t *data, uint32_t length);

/*
 * Poll this from the main loop or a task.
 * Returns true once for each valid command.
 */
bool USB_FloatParser_TakeCommand(float *value);

#endif
