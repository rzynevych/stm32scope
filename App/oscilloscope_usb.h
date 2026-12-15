#ifndef OSCILLOSCOPE_USB_H_
#define OSCILLOSCOPE_USB_H_

#include <stdint.h>

#include "oscilloscope_command_parser.h"

void usb_transport_init(void);
void usb_transport_rx_task_init(command_frame_handler_t handler);
void usb_transport_rx_data_from_isr(const uint8_t *data, uint32_t length);
uint32_t usb_transport_rx_dropped_bytes(void);
uint8_t usb_transport_send(const uint8_t *data, uint16_t length);

#endif /* OSCILLOSCOPE_USB_H_ */
