/*
 * oscilloscope_acquisition.h
 *
 * ADC DMA and sample ring-buffer interface.
 */

#ifndef OSCILLOSCOPE_ACQUISITION_H_
#define OSCILLOSCOPE_ACQUISITION_H_

#include <stdbool.h>
#include <stdint.h>

/* Call from the task that should receive notifications for completed subbuffers. */
void acquisition_start(void);

/* Stops TIM2 and configures the rate. Resume sampling after resetting app state. */
bool acquisition_set_sample_rate(uint8_t sample_rate, uint32_t *sampling_period_ns);
void acquisition_resume_sampling(void);

/* Returns one ready subbuffer, its ring sample index, and whether older data was skipped. */
bool acquisition_next_subbuffer(const uint16_t **samples,
		uint32_t *subbuffer_start_index,
		bool *skipped_old_subbuffers);
/* Copies samples directly from the ring buffer, wrapping at the ring boundary. */
void acquisition_copy_ring_samples(uint32_t start_index, void *destination, uint32_t sample_count);

#endif /* OSCILLOSCOPE_ACQUISITION_H_ */
