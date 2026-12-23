/*
 * oscolloscope.c
 *
 *  Created on: 9 May 2026
 *      Author: Ruslan Zynevych
 */

#include "main.h"
#include "cmsis_os.h"
#include "oscilloscope_acquisition.h"
#include "oscilloscope_protocol.h"
#include "oscilloscope_tasks.h"
#include "oscilloscope_usb.h"
#include "tim.h"

#include <string.h>

static uint8_t _data_msg_buf[DATA_MSG_SIZE];
static uint8_t _setting_msg_buf[SAMP_PERIOD_MSG_SIZE] = {HEADER_BYTE1, HEADER_BYTE2};

static OscilloscopeState _osc_state = {.data_length = MSG_SAMPLES_COUNT * SAMPLE_SIZE, .sampling_period_ns = 500};
static TriggerSettings _trg_settings = {.mode = TRIGGER_MODE_AUTO, .direction = TRIGGER_DIRECTION_RISING};
static TriggerSearchState _trg_srch_state = {0};

static uint32_t _current_time = 0;
static uint8_t  _usb_connected = 0;

static void send_usb_msg(const uint8_t *data, uint16_t length)
{
	if (_usb_connected) {
		(void)usb_transport_send(data, length);
	}
}

static void search_trigger()
{
	if (!_usb_connected) {
		_trg_srch_state.position = TRG_NPOS;
		return;
	}

	if (_trg_srch_state.pause) {
		return;
	}

	// skip trigger to keep trigger period over MIN_TRIGGER_PERIOD_MS
	if (_current_time - _trg_srch_state.last_trg_time < MIN_TRIGGER_PERIOD_MS) {
		return;
	}

	const uint16_t *subbuffer;
	uint32_t subbuffer_start_index;
	bool skipped_old_subbuffers;
	if (!acquisition_next_subbuffer(&subbuffer, &subbuffer_start_index, &skipped_old_subbuffers)) {
		return;
	}
	if (skipped_old_subbuffers) {
		_trg_srch_state.armed = 0;
	}

	_trg_srch_state.search_start_ms = TIM5->CNT;

	TriggerSettings trigger;
	taskENTER_CRITICAL(); // guarantees that settings aren't partially updated
	trigger = _trg_settings;
	taskEXIT_CRITICAL();

	/* Negating falling-edge samples lets both directions use the same low-to-high hysteresis test. */
	int16_t trg_signed_adc_val = (int32_t)trigger.direction * ADC_MAX_INT_VAL * (ADC_MID_VOLTAGE_MV + trigger.val_mv)/ADC_MAX_VOLTAGE_MV;
	for (uint32_t i = 0; i < SUBBUFFER_SIZE; ++i) {
		int16_t val = trigger.direction * subbuffer[i];
		if (val < trg_signed_adc_val - TRG_HYST) {
			_trg_srch_state.armed = 1;
		}
		if (_trg_srch_state.armed && val > trg_signed_adc_val + TRG_HYST) {
			_trg_srch_state.position = subbuffer_start_index + i;
			_trg_srch_state.armed = 0;
			_trg_srch_state.last_trg_time = _current_time;
			break;
		}
	}
	_trg_srch_state.search_time_ms += TIM5->CNT - _trg_srch_state.search_start_ms;

	if (trigger.mode == TRIGGER_MODE_AUTO && _trg_srch_state.position == TRG_NPOS && _current_time - _trg_srch_state.last_trg_time > AUTO_TRIGGER_PERIOD_MS) {
		_trg_srch_state.position = (subbuffer_start_index + SUBBUFFER_SIZE) % RING_BUFF_SIZE;
	}
}

static void send_data()
{
	/* Include one subbuffer before the trigger point, then copy a stable ring snapshot. */
	uint32_t capture_start = (_trg_srch_state.position + RING_BUFF_SIZE - SUBBUFFER_SIZE) % RING_BUFF_SIZE;

	taskENTER_CRITICAL(); // Defer ring-writing callbacks until the snapshot is complete
	acquisition_copy_ring_samples(capture_start, _data_msg_buf + DATA_MSG_HEADER_FULL_SIZE, MSG_SAMPLES_COUNT);
	taskEXIT_CRITICAL();

	_data_msg_buf[HEADER_SIZE + MSG_TYPE_SIZE] = _osc_state.data_msg_seq;
	_osc_state.data_msg_seq++;

//	_trg_srch_state.search_time_ms = TIM5->CNT - _trg_srch_state.search_start_ms;
	memcpy(_data_msg_buf + HEADER_SIZE + MSG_TYPE_SIZE + SEQ_SIZE + DATA_LENGTH_SIZE, &_trg_srch_state.search_time_ms, sizeof(uint32_t));
	_trg_srch_state.position = TRG_NPOS;
	send_usb_msg((uint8_t*)_data_msg_buf, DATA_MSG_SIZE);
}

void main_task(void *argument)
{
	// Start ADC, DMA and sampling timer
	acquisition_start();
	HAL_TIM_Base_Start(&htim5);

	_data_msg_buf[0] = HEADER_BYTE1;
	_data_msg_buf[1] = HEADER_BYTE2;
	_data_msg_buf[2] = MSG_TYPE_DATA;
	_data_msg_buf[DATA_MSG_SIZE - 2] = FOOTER_BYTE1;
	_data_msg_buf[DATA_MSG_SIZE - 1] = FOOTER_BYTE2;

	_trg_srch_state.position = TRG_NPOS;

	uint32_t offset = HEADER_SIZE + MSG_TYPE_SIZE + SEQ_SIZE;
	memcpy(_data_msg_buf + offset, &_osc_state.data_length, DATA_LENGTH_SIZE);

	osDelay(USB_CONNECT_DELAY_MS); // wait for USB connection

	uint32_t last_blink_time = 0;
	for(;;)
	{
		ulTaskNotifyTake(pdTRUE, osWaitForever); // wait for next subbuffer
		_current_time = HAL_GetTick();
		search_trigger();
		if (_trg_srch_state.position != TRG_NPOS) {
			if (_trg_settings.mode == TRIGGER_MODE_SINGLE) {
				/* A single capture stays paused until a command resumes search. */
				_trg_srch_state.pause = 1;
			}
			send_data();
		}

		if (_current_time - last_blink_time > LED_BLINK_PERIOD_MS) {
			last_blink_time = _current_time;
			HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
		}
	}
}

static void handle_set_trigger(const uint8_t *command)
{
	size_t offset = CMD_START_POS;
	int16_t trigger_val;
	uint8_t trigger_mode;
	int8_t	trigger_direction;
	trigger_mode = command[offset] & TRIGGER_MODE_MASK;
	trigger_direction = ((command[offset] & 0x80) >> TRIGGER_DIRECTION_BIT_POS) ? TRIGGER_DIRECTION_FALLING : TRIGGER_DIRECTION_RISING;
	offset += TRIGGER_MODE_SIZE;
	memcpy(&trigger_val, command + offset, TRIGGER_VAL_SIZE);

	taskENTER_CRITICAL(); // for thread safe settings update
	_trg_settings.mode = trigger_mode;
	_trg_settings.direction = trigger_direction;
	_trg_settings.val_mv = trigger_val * ATTENUATION_FACTOR;
	_trg_srch_state.pause = 0;
	_trg_srch_state.armed = 0;
	taskEXIT_CRITICAL();

	offset = HEADER_SIZE;
	_setting_msg_buf[offset] = MSG_TYPE_TRIGGER;
	offset += MSG_TYPE_SIZE;
	_setting_msg_buf[offset] = _trg_settings.mode;
	offset += TRIGGER_MODE_SIZE;
	memcpy(_setting_msg_buf + offset, &trigger_val, TRIGGER_VAL_SIZE);
	send_usb_msg((uint8_t*)_setting_msg_buf, TRIGGER_MSG_SIZE);
}

static void handle_set_samp_rate(const uint8_t *command)
{
	size_t offset = CMD_START_POS;
	uint8_t samp_rate = command[offset];
	uint32_t sampling_period_ns;
	if (!acquisition_set_sample_rate(samp_rate, &sampling_period_ns)) {
		return;
	}

	taskENTER_CRITICAL();
	_osc_state.sampling_period_ns = sampling_period_ns;
	_trg_srch_state.pause = 0;
	_trg_srch_state.armed = 0;
	taskEXIT_CRITICAL();

	acquisition_resume_sampling();

	offset = HEADER_SIZE;
	_setting_msg_buf[offset] = MSG_TYPE_SAMP_RATE;
	offset += MSG_TYPE_SIZE;
	memcpy(_setting_msg_buf + offset, &_osc_state.sampling_period_ns, SAMPLING_PERIOD_SIZE);
	offset += SAMPLING_PERIOD_SIZE;
	send_usb_msg((uint8_t*)_setting_msg_buf, SAMP_PERIOD_MSG_SIZE);
}

void command_handle_frame(const uint8_t *command)
{
	const size_t payload_offset = HEADER_SIZE + CMD_LEN_SIZE;
	uint8_t msg_len = command[HEADER_SIZE];

	uint8_t cmd_type = command[payload_offset];
	switch (cmd_type) {
	case CMD_TYPE_TRIGGER:
		if (msg_len != CMD_TYPE_SIZE + TRIGGER_MODE_SIZE + TRIGGER_VAL_SIZE) {
			return;
		}
		handle_set_trigger(command);
		break;
	case CMD_TYPE_SAMP_RATE:
		if (msg_len != CMD_TYPE_SIZE + SAMP_RATE_SIZE) {
			return;
		}
		_usb_connected = 1;
		handle_set_samp_rate(command);
		break;
	case CMD_TYPE_DISCONNECT:
		if (msg_len != CMD_TYPE_SIZE) {
			return;
		}
		_usb_connected = 0;
		break;
	default:
		return;
	}
}

void main_task_init()
{
	const osThreadAttr_t main_task_attributes = {
		.name = "main_task",
		.stack_size = 128 * 4,
		.priority = (osPriority_t) osPriorityAboveNormal,
	};

	(void)osThreadNew(main_task, NULL, &main_task_attributes);
}
