/*
 * oscolloscope.c
 *
 *  Created on: 9 May 2026
 *      Author: Ruslan Zynevych
 */

#include "main.h"
#include "cmsis_os.h"
#include "oscilloscope_protocol.h"
#include "oscilloscope_tasks.h"
#include "oscilloscope_usb.h"
#include "adc.h"
#include "tim.h"

#include <string.h>

static uint16_t _adc_buf[ADC_BUF_SIZE];
static uint16_t _ring_buf[RING_BUFF_SIZE];
static uint8_t _data_msg_buf[DATA_MSG_SIZE];
static uint8_t _setting_msg_buf[SAMP_PERIOD_MSG_SIZE] = {HEADER_BYTE1, HEADER_BYTE2};

static OscilloscopeState _osc_state = {.data_length = MSG_SAMPLES_COUNT * SAMPLE_SIZE, .sampling_period_ns = 500};
static TriggerSettings _trg_settings = {.mode = TRIGGER_MODE_AUTO, .direction = TRIGGER_DIRECTION_RISING};
static TriggerSearchState _trg_srch_state = {0};

static volatile uint32_t _ring_buf_pos = 0;
static volatile uint32_t _last_written_subbuff = 0;

static uint32_t _current_time = 0;
static uint8_t  _usb_connected = 0;

static osThreadId_t _main_task_handle;

static void send_usb_msg(const uint8_t *data, uint16_t length)
{
	if (_usb_connected) {
		(void)usb_transport_send(data, length);
	}
}

static void copy_samples(uint16_t *src)
{
	BaseType_t higherPriorityTaskWoken = pdFALSE;
	if (_osc_state.oversamp_factor == 0) {
		_ring_buf_pos = (_ring_buf_pos + SUBBUFFER_SIZE) % RING_BUFF_SIZE;
		memcpy(_ring_buf + _ring_buf_pos, src, SUBBUFFER_SIZE * sizeof(uint16_t));
		_last_written_subbuff = _ring_buf_pos / SUBBUFFER_SIZE;
		vTaskNotifyGiveFromISR(_main_task_handle, &higherPriorityTaskWoken);
	} else {
		uint32_t sum = 0;
		int i = 0;
		for (; i < SUBBUFFER_SIZE; ++i) {
			if (i != 0 && i % _osc_state.oversamp_factor == 0) {
				_ring_buf[_ring_buf_pos + i / _osc_state.oversamp_factor - 1] = sum / _osc_state.oversamp_factor;
				sum = 0;
			}
			sum += src[i];
		}
		_ring_buf[_ring_buf_pos + i / _osc_state.oversamp_factor - 1] = sum / _osc_state.oversamp_factor;
		_ring_buf_pos = (_ring_buf_pos + SUBBUFFER_SIZE / _osc_state.oversamp_factor) % RING_BUFF_SIZE;
		if (_ring_buf_pos % SUBBUFFER_SIZE == 0) {
			_last_written_subbuff = (SUBBUFFER_COUNT + _ring_buf_pos / SUBBUFFER_SIZE - 1) % SUBBUFFER_COUNT;
			vTaskNotifyGiveFromISR(_main_task_handle, &higherPriorityTaskWoken);
		}
	}
	portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc)
{
	copy_samples(_adc_buf);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
	copy_samples(_adc_buf + SUBBUFFER_SIZE);
}

// Calculate distance between subbuffers
static inline uint32_t subbuff_distance(uint32_t front, uint32_t back)
{
	int32_t dist = front - back;
	if (dist < 0) {
		dist += SUBBUFFER_COUNT;
	}
	return dist;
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

	// Calculate distance from current_subbuff to last_written_subbuff
	uint32_t dist = subbuff_distance(_last_written_subbuff, _trg_srch_state.current_subbuff);
	if (dist == 0) {
		return;
	}
	if (dist > 1) {
		_trg_srch_state.current_subbuff = (_trg_srch_state.current_subbuff + dist - 1) % SUBBUFFER_COUNT;
		_trg_srch_state.armed = 0;
	}

	_trg_srch_state.search_start_ms = TIM5->CNT;

	TriggerSettings trigger;
	taskENTER_CRITICAL(); // guarantees that settings aren't partially updated
	trigger = _trg_settings;
	taskEXIT_CRITICAL();

	int16_t trigger_int_val = (int32_t)trigger.direction * ADC_MAX_INT_VAL * (ADC_MID_VOLTAGE_MV + trigger.val_mv)/ADC_MAX_VOLTAGE_MV;
	for (int i = _trg_srch_state.current_subbuff * SUBBUFFER_SIZE; i < (_trg_srch_state.current_subbuff + 1) * SUBBUFFER_SIZE; ++i) {
		int16_t val = trigger.direction * _ring_buf[i];
		if (val < trigger_int_val - TRG_HYST) {
			_trg_srch_state.armed = 1;
		}
		if (_trg_srch_state.armed && val > trigger_int_val + TRG_HYST) {
			_trg_srch_state.position = i;
			_trg_srch_state.armed = 0;
			break;
		}
	}
	_trg_srch_state.current_subbuff = (_trg_srch_state.current_subbuff + 1) % SUBBUFFER_COUNT;
	_trg_srch_state.search_time_ms += TIM5->CNT - _trg_srch_state.search_start_ms;

	if (trigger.mode == TRIGGER_MODE_AUTO && _trg_srch_state.position == TRG_NPOS && _current_time - _trg_srch_state.last_trg_time > AUTO_TRIGGER_PERIOD_MS) {
		_trg_srch_state.position = _last_written_subbuff * SUBBUFFER_SIZE;
	}
}

static void send_data()
{
	uint16_t *first_src;
	uint32_t first_len;
	uint16_t *second_src = NULL;
	uint32_t second_len = 0;
	if (_trg_srch_state.position < SUBBUFFER_SIZE) {
		first_len = SUBBUFFER_SIZE - _trg_srch_state.position;
		first_src = _ring_buf + RING_BUFF_SIZE - first_len;
		second_len = MSG_SAMPLES_COUNT - first_len;
		second_src = _ring_buf;
	} else if (_trg_srch_state.position > (SUBBUFFER_COUNT - 1) * SUBBUFFER_SIZE) {
		first_len = RING_BUFF_SIZE - (_trg_srch_state.position - SUBBUFFER_SIZE);
		first_src = _ring_buf + _trg_srch_state.position - SUBBUFFER_SIZE;
		second_len = MSG_SAMPLES_COUNT - first_len;
		second_src = _ring_buf;
	} else {
		first_src = _ring_buf + _trg_srch_state.position - SUBBUFFER_SIZE;
		first_len = MSG_SAMPLES_COUNT;
	}
	memcpy(_data_msg_buf + DATA_MSG_HEADER_FULL_SIZE, first_src, first_len * SAMPLE_SIZE);
	if (second_src) {
		memcpy(_data_msg_buf + DATA_MSG_HEADER_FULL_SIZE + first_len * SAMPLE_SIZE, second_src, second_len * SAMPLE_SIZE);
	}

	_data_msg_buf[HEADER_SIZE + MSG_TYPE_SIZE] = _osc_state.data_msg_seq;
	_osc_state.data_msg_seq++;

//	_trg_srch_state.search_time_ms = TIM5->CNT - _trg_srch_state.search_start_ms;
	memcpy(_data_msg_buf + HEADER_SIZE + MSG_TYPE_SIZE + SEQ_SIZE + DATA_LENGTH_SIZE, &_trg_srch_state.search_time_ms, TRIGGER_SEARCH_TIME_SIZE);
	_trg_srch_state.position = TRG_NPOS;
	_trg_srch_state.last_trg_time = _current_time;
	send_usb_msg((uint8_t*)_data_msg_buf, DATA_MSG_SIZE);
}

void main_task(void *argument)
{
	// Start ADC DMA and timer
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)_adc_buf, ADC_BUF_SIZE);
	HAL_TIM_Base_Start(&htim2);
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
	uint32_t adc_timer_period;
	uint32_t sampling_period_ns;
	uint32_t oversamp_fact;
	switch (samp_rate) {
	case SR_2MSPS:
		adc_timer_period = SR_PERIOD_2MSPS;
		oversamp_fact = OVS_FACT_2MSPS;
		sampling_period_ns = 500;
		break;
	case SR_1MSPS:
		adc_timer_period = SR_PERIOD_1MSPS;
		oversamp_fact = OVS_FACT_1MSPS;
		sampling_period_ns = 1000;
		break;
	case SR_100KSPS:
		adc_timer_period = SR_PERIOD_100KSPS;
		oversamp_fact = OVS_FACT_100KSPS;
		sampling_period_ns = 10000;
		break;
	case SR_10KSPS:
		adc_timer_period = SR_PERIOD_10KSPS;
		oversamp_fact = OVS_FACT_10KSPS;
		sampling_period_ns = 100000;
		break;
	default:
		return;
	}

	HAL_TIM_Base_Stop(&htim2);

	taskENTER_CRITICAL();
	_ring_buf_pos = 0;
	_osc_state.oversamp_factor = oversamp_fact;
	_osc_state.sampling_period_ns = sampling_period_ns;
	_trg_srch_state.current_subbuff = 0;
	_trg_srch_state.pause = 0;
	_trg_srch_state.armed = 0;
	taskEXIT_CRITICAL();

	__HAL_TIM_SET_COUNTER(&htim2, 0);
	__HAL_TIM_SET_AUTORELOAD(&htim2, adc_timer_period - 1);

	HAL_TIM_Base_Start(&htim2);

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

	_main_task_handle = osThreadNew(main_task, NULL, &main_task_attributes);
}
