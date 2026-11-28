#include "usb_float_parser.h"

#include <stdlib.h>
#include <errno.h>
#include <math.h>
#include <stddef.h>

#define USB_FLOAT_LINE_MAX  32U

static char line_buffer[USB_FLOAT_LINE_MAX];
static uint32_t line_length;
static bool discard_line;

/* Single-producer (USB callback), single-consumer (main/task) mailbox. */
static volatile uint32_t command_pending;
static volatile float command_value;

static void parse_complete_line(void)
{
    char *end_ptr = NULL;
    float value;

    if (line_length == 0U) {
        return;
    }

    line_buffer[line_length] = '\0';

    errno = 0;
    value = strtof(line_buffer, &end_ptr);

    /* Reject empty, partially parsed, overflowed and NaN/Inf values. */
    if (end_ptr == line_buffer || errno == ERANGE || !isfinite(value)) {
        return;
    }

    while ((*end_ptr == ' ') || (*end_ptr == '\t')) {
        end_ptr++;
    }

    if (*end_ptr != '\0') {
        return;
    }

    if ((value < -1.0f) || (value > 1.0f)) {
        return;
    }

    command_value = value;
    command_pending = 1U;
}

void USB_FloatParser_Push(const uint8_t *data, uint32_t length)
{
    uint32_t i;

    if (data == NULL) {
        return;
    }

    for (i = 0U; i < length; i++) {
        uint8_t ch = data[i];

        if (ch == '\n') {
            if (!discard_line) {
                parse_complete_line();
            }

            line_length = 0U;
            discard_line = false;
            continue;
        }

        if (ch == '\r') {
            continue;
        }

        if (discard_line) {
            continue;
        }

        if (line_length < (USB_FLOAT_LINE_MAX - 1U)) {
            line_buffer[line_length++] = (char)ch;
        } else {
            /* Oversized line: discard until next LF to resynchronize. */
            line_length = 0U;
            discard_line = true;
        }
    }
}

bool USB_FloatParser_TakeCommand(float *value)
{
    if ((value == NULL) || (command_pending == 0U)) {
        return false;
    }

    *value = command_value;
    command_pending = 0U;
    return true;
}
