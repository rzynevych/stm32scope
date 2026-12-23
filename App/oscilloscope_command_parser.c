#include "oscilloscope_command_parser.h"

#include <string.h>

#include "oscilloscope_protocol.h"

#define CMD_MAX_FRAME_SIZE (HEADER_SIZE + CMD_LEN_SIZE + CMD_TYPE_SIZE + CMD_MAX_PAYLOAD_SIZE + CMD_CRC_SIZE)

typedef enum {
	PARSING_HEADER,
	PARSING_LENGTH,
	PARSING_FRAME
} parser_state_t;

typedef enum {
	PARSING_SUCCESS,
	PARSING_CONTINUE,
	PARSING_DATA_END,
	PARSING_ERROR
} parser_result_t;

static parser_state_t _parser_state;
static uint8_t _rx_buffer[CMD_MAX_FRAME_SIZE];
static size_t _rx_length;
static uint8_t _payload_length;
static command_frame_handler_t _frame_handler;

static uint8_t crc8(const uint8_t *data, size_t length)
{
	/* CRC-8/ATM (polynomial 0x07), applied to the command type and payload. */
	uint8_t crc = 0;
	for (size_t i = 0; i < length; ++i) {
		crc ^= data[i];
		for (uint8_t bit = 0; bit < 8; ++bit) {
			if (crc & 0x80) {
				crc = (uint8_t)((crc << 1) ^ 0x07);
			} else {
				crc <<= 1;
			}
		}
	}
	return crc;
}

static void remove_rx_prefix(size_t count)
{
	if (count < _rx_length) {
		memmove(_rx_buffer, _rx_buffer + count, _rx_length - count);
	}
	_rx_length -= count;
}

static void reset_to_header(void)
{
	_parser_state = PARSING_HEADER;
	_payload_length = 0;
}

static parser_result_t parse_header(void)
{
	for (size_t i = 0; i + 1 < _rx_length; ++i) {
		if (_rx_buffer[i] == HEADER_BYTE1 && _rx_buffer[i + 1] == HEADER_BYTE2) {
			remove_rx_prefix(i);
			_parser_state = PARSING_LENGTH;
			return PARSING_CONTINUE;
		}
	}

	/* Keep a possible first header byte if the pair spans two reads. */
	if (_rx_length > 0 && _rx_buffer[_rx_length - 1] == HEADER_BYTE1) {
		_rx_buffer[0] = HEADER_BYTE1;
		_rx_length = 1;
	} else {
		_rx_length = 0;
	}
	return PARSING_DATA_END;
}

static parser_result_t parse_length(void)
{
	if (_rx_length < HEADER_SIZE + CMD_LEN_SIZE) {
		return PARSING_DATA_END;
	}

	_payload_length = _rx_buffer[HEADER_SIZE];
	if (_payload_length < CMD_TYPE_SIZE ||
		_payload_length > CMD_TYPE_SIZE + CMD_MAX_PAYLOAD_SIZE) {
		/* Drop one byte and search again so a later header can resynchronize the stream. */
		remove_rx_prefix(1);
		reset_to_header();
		return PARSING_ERROR;
	}

	_parser_state = PARSING_FRAME;
	return PARSING_CONTINUE;
}

static parser_result_t parse_frame(void)
{
	size_t frame_length = HEADER_SIZE + CMD_LEN_SIZE + _payload_length + CMD_CRC_SIZE;
	if (_rx_length < frame_length) {
		return PARSING_DATA_END;
	}

	const size_t payload_offset = HEADER_SIZE + CMD_LEN_SIZE;
	uint8_t expected_crc = crc8(_rx_buffer + payload_offset, _payload_length);
	uint8_t received_crc = _rx_buffer[frame_length - CMD_CRC_SIZE];
	if (received_crc != expected_crc) {
		/* The header may have been a false match; shift by one byte and scan again. */
		remove_rx_prefix(1);
		reset_to_header();
		return PARSING_ERROR;
	}

	if (_frame_handler != NULL) {
		_frame_handler(_rx_buffer);
	}
	remove_rx_prefix(frame_length);
	reset_to_header();
	return PARSING_SUCCESS;
}

static parser_result_t parse_iteration(void)
{
	switch (_parser_state) {
	case PARSING_HEADER:
		return parse_header();
	case PARSING_LENGTH:
		return parse_length();
	case PARSING_FRAME:
		return parse_frame();
	}

	reset_to_header();
	return PARSING_ERROR;
}

static void parse_available_data(void)
{
	parser_result_t result;
	do {
		result = parse_iteration();
	} while (result != PARSING_DATA_END);
}

void command_parser_init(command_frame_handler_t handler)
{
	_frame_handler = handler;
	command_parser_reset();
}

void command_parser_reset(void)
{
	_parser_state = PARSING_HEADER;
	_rx_length = 0;
	_payload_length = 0;
}

void command_parser_feed(const uint8_t *data, size_t length)
{
	/* USB reads can end mid-frame or contain several frames, so parsing retains unconsumed bytes. */
	while (length > 0) {
		if (_rx_length == sizeof(_rx_buffer)) {
			remove_rx_prefix(1);
			reset_to_header();
		}

		size_t available = sizeof(_rx_buffer) - _rx_length;
		size_t count = length < available ? length : available;
		memcpy(_rx_buffer + _rx_length, data, count);
		_rx_length += count;
		data += count;
		length -= count;

		parse_available_data();
	}
}
