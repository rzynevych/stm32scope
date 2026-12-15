#ifndef OSCILLOSCOPE_COMMAND_PARSER_H_
#define OSCILLOSCOPE_COMMAND_PARSER_H_

#include <stddef.h>
#include <stdint.h>

typedef void (*command_frame_handler_t)(const uint8_t *frame);

void command_parser_init(command_frame_handler_t handler);
void command_parser_reset(void);
void command_parser_feed(const uint8_t *data, size_t length);

#endif /* OSCILLOSCOPE_COMMAND_PARSER_H_ */
