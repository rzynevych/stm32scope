/*
 * oscilloscope_acquisition.c
 *
 * ADC DMA handling, sample-rate configuration, and ring-buffer access.
 */

#include "main.h"
#include "oscilloscope_acquisition.h"
#include "oscilloscope_protocol.h"
#include "adc.h"
#include "tim.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stddef.h>
#include <string.h>

static uint16_t _adc_buf[ADC_BUF_SIZE];
static uint16_t _ring_buf[RING_BUFF_SIZE];

static volatile uint32_t _ring_buf_pos = 0;
static volatile uint32_t _last_written_subbuff = 0;
static volatile uint32_t _oversamp_factor = 0;
static uint32_t _current_subbuff = 0;

static TaskHandle_t _notify_task_handle;

static inline uint32_t subbuffer_distance(uint32_t front, uint32_t back)
{
	int32_t distance = front - back;
	if (distance < 0) {
		distance += SUBBUFFER_COUNT;
	}
	return distance;
}

/* Each DMA callback supplies half a DMA buffer; averaging may combine several callbacks into one subbuffer. */
static void copy_samples_from_dma(uint16_t *src)
{
	BaseType_t higherPriorityTaskWoken = pdFALSE;
	uint32_t oversamp_factor = _oversamp_factor;

	/* A zero factor preserves every ADC sample; a nonzero factor averages groups before storing them. */
	if (oversamp_factor == 0) {
		_ring_buf_pos = (_ring_buf_pos + SUBBUFFER_SIZE) % RING_BUFF_SIZE;
		memcpy(_ring_buf + _ring_buf_pos, src, SUBBUFFER_SIZE * sizeof(uint16_t));
		_last_written_subbuff = _ring_buf_pos / SUBBUFFER_SIZE;
		vTaskNotifyGiveFromISR(_notify_task_handle, &higherPriorityTaskWoken);
	} else {
		uint32_t sum = 0;
		uint32_t i = 0;
		for (; i < SUBBUFFER_SIZE; ++i) {
			if (i != 0 && i % oversamp_factor == 0) {
				_ring_buf[_ring_buf_pos + i / oversamp_factor - 1] = sum / oversamp_factor;
				sum = 0;
			}
			sum += src[i];
		}
		_ring_buf[_ring_buf_pos + i / oversamp_factor - 1] = sum / oversamp_factor;
		_ring_buf_pos = (_ring_buf_pos + SUBBUFFER_SIZE / oversamp_factor) % RING_BUFF_SIZE;
		if (_ring_buf_pos % SUBBUFFER_SIZE == 0) {
			_last_written_subbuff = (SUBBUFFER_COUNT + _ring_buf_pos / SUBBUFFER_SIZE - 1) % SUBBUFFER_COUNT;
			vTaskNotifyGiveFromISR(_notify_task_handle, &higherPriorityTaskWoken);
		}
	}
	portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
	(void)hadc;
	copy_samples_from_dma(_adc_buf);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	(void)hadc;
	copy_samples_from_dma(_adc_buf + SUBBUFFER_SIZE);
}

void acquisition_start(void)
{
	_notify_task_handle = xTaskGetCurrentTaskHandle();
	(void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)_adc_buf, ADC_BUF_SIZE);
	(void)HAL_TIM_Base_Start(&htim2);
}

bool acquisition_set_sample_rate(uint8_t sample_rate, uint32_t *sampling_period_ns)
{
	uint32_t adc_timer_period;
	uint32_t oversamp_factor;
	uint32_t period_ns;

	if (sampling_period_ns == NULL) {
		return false;
	}

	switch (sample_rate) {
	case SR_2MSPS:
		adc_timer_period = SR_PERIOD_2MSPS;
		oversamp_factor = OVS_FACT_2MSPS;
		period_ns = 500;
		break;
	case SR_1MSPS:
		adc_timer_period = SR_PERIOD_1MSPS;
		oversamp_factor = OVS_FACT_1MSPS;
		period_ns = 1000;
		break;
	case SR_100KSPS:
		/* Keep ADC conversions at 1 MSa/s and average groups of ten in software. */
		adc_timer_period = SR_PERIOD_1MSPS;
		oversamp_factor = OVS_FACT_100KSPS;
		period_ns = 10000;
		break;
	case SR_10KSPS:
		/* Keep ADC conversions at 1 MSa/s and average groups of one hundred in software. */
		adc_timer_period = SR_PERIOD_1MSPS;
		oversamp_factor = OVS_FACT_10KSPS;
		period_ns = 100000;
		break;
	default:
		return false;
	}

	(void)HAL_TIM_Base_Stop(&htim2);

	taskENTER_CRITICAL();
	_ring_buf_pos = 0;
	_oversamp_factor = oversamp_factor;
	_current_subbuff = 0;
	taskEXIT_CRITICAL();

	__HAL_TIM_SET_COUNTER(&htim2, 0);
	__HAL_TIM_SET_AUTORELOAD(&htim2, adc_timer_period - 1);
	*sampling_period_ns = period_ns;

	/* The caller resets trigger-search state before restarting TIM2. */
	return true;
}

void acquisition_resume_sampling(void)
{
	(void)HAL_TIM_Base_Start(&htim2);
}

bool acquisition_next_subbuffer(const uint16_t **samples,
		uint32_t *subbuffer_start_index,
		bool *skipped_old_subbuffers)
{
	if (samples == NULL || subbuffer_start_index == NULL || skipped_old_subbuffers == NULL) {
		return false;
	}

	taskENTER_CRITICAL();
	uint32_t last_written_subbuff = _last_written_subbuff;
	uint32_t distance = subbuffer_distance(last_written_subbuff, _current_subbuff);
	if (distance == 0) {
		taskEXIT_CRITICAL();
		return false;
	}

	*skipped_old_subbuffers = distance > 1;
	if (*skipped_old_subbuffers) {
		/* The consumer fell behind; resume at the block before last_written_subbuff. */
		_current_subbuff = (_current_subbuff + distance - 1) % SUBBUFFER_COUNT;
	}

	*subbuffer_start_index = _current_subbuff * SUBBUFFER_SIZE;
	*samples = _ring_buf + *subbuffer_start_index;
	_current_subbuff = (_current_subbuff + 1) % SUBBUFFER_COUNT;
	taskEXIT_CRITICAL();
	return true;
}

void acquisition_copy_ring_samples(uint32_t start_index, void *destination, uint32_t sample_count)
{
	if (destination == NULL) {
		return;
	}

	uint8_t *output = destination;
	start_index %= RING_BUFF_SIZE;
	while (sample_count > 0) {
		uint32_t contiguous_count = RING_BUFF_SIZE - start_index;
		if (contiguous_count > sample_count) {
			contiguous_count = sample_count;
		}

		uint32_t copy_size = contiguous_count * sizeof(uint16_t);
		memcpy(output, _ring_buf + start_index, copy_size);
		output += copy_size;
		sample_count -= contiguous_count;
		start_index = 0;
	}
}
