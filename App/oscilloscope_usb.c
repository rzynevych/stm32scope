#include "oscilloscope_usb.h"

#include <string.h>

#include "cmsis_os.h"
#include "main.h"
#include "oscilloscope_protocol.h"
#include "stream_buffer.h"
#include "usbd_cdc_if.h"

#define USB_RX_STREAM_BUFFER_SIZE 256
#define USB_RX_CHUNK_SIZE 64

static StaticStreamBuffer_t _rx_stream_control;
static uint8_t _rx_stream_storage[USB_RX_STREAM_BUFFER_SIZE];
static StreamBufferHandle_t _rx_stream;
static uint8_t _rx_chunk[USB_RX_CHUNK_SIZE];
static uint8_t _tx_buffer[DATA_MSG_SIZE];
static osSemaphoreId_t _tx_available;
static volatile BaseType_t _rx_overflowed;
static volatile uint32_t _rx_dropped_bytes;

static void tx_complete(void)
{
	/* The CDC completion callback releases the buffer for the next serialized send. */
	osSemaphoreRelease(_tx_available);
}

void usb_transport_init(void)
{
	_rx_stream = xStreamBufferCreateStatic(
		USB_RX_STREAM_BUFFER_SIZE,
		1,
		_rx_stream_storage,
		&_rx_stream_control);
	if (_rx_stream == NULL) {
		Error_Handler();
	}

	_tx_available = osSemaphoreNew(1, 1, NULL);
	if (_tx_available == NULL) {
		Error_Handler();
	}
	g_cdc_tratsmit_cplt_callback = tx_complete;
}

uint8_t usb_transport_send(const uint8_t *data, uint16_t length)
{
	if (length > sizeof(_tx_buffer) || _tx_available == NULL ||
		osSemaphoreAcquire(_tx_available, osWaitForever) != osOK) {
		return USBD_FAIL;
	}

	memcpy(_tx_buffer, data, length);
	uint8_t result = CDC_Transmit_FS(_tx_buffer, length);
	if (result != USBD_OK) {
		osSemaphoreRelease(_tx_available);
	}
	return result;
}

void usb_transport_rx_data_from_isr(const uint8_t *data, uint32_t length)
{
	BaseType_t higher_priority_task_woken = pdFALSE;
	if (_rx_stream != NULL && length > 0) {
		size_t sent = xStreamBufferSendFromISR(_rx_stream, data, length, &higher_priority_task_woken);
		if (sent != length) {
			_rx_overflowed = pdTRUE;
			_rx_dropped_bytes += length - (uint32_t)sent;
		}
	}
	portYIELD_FROM_ISR(higher_priority_task_woken);
}

uint32_t usb_transport_rx_dropped_bytes(void)
{
	return _rx_dropped_bytes;
}

static void usb_rx_task(void *argument)
{
	(void)argument;
	for (;;) {
		size_t received = xStreamBufferReceive(_rx_stream, _rx_chunk, sizeof(_rx_chunk), portMAX_DELAY);
		taskENTER_CRITICAL();
		BaseType_t overflowed = _rx_overflowed;
		_rx_overflowed = pdFALSE;
		taskEXIT_CRITICAL();
		if (overflowed) {
			/* Dropped stream bytes may have split a frame; discard parser state before continuing. */
			command_parser_reset();
		}
		command_parser_feed(_rx_chunk, received);
	}
}

void usb_transport_rx_task_init(command_frame_handler_t handler)
{
	static const osThreadAttr_t task_attributes = {
		.name = "usb_in_task",
		.stack_size = 128 * 4,
		.priority = (osPriority_t)osPriorityNormal,
	};

	command_parser_init(handler);
	if (osThreadNew(usb_rx_task, NULL, &task_attributes) == NULL) {
		Error_Handler();
	}
}
