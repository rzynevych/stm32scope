# Firmware instructions

## Component

STM32F411 firmware in C, built around STM32 HAL, CubeMX configuration, FreeRTOS, and the STM32 USB Device CDC stack. ADC DMA acquisition, sample-rate configuration, and ring-buffer management are in `App/oscilloscope_acquisition.c`. Trigger search, capture construction, and command dispatch are in `App/oscolloscope.c`. Command framing and CRC parsing are in `App/oscilloscope_command_parser.c`; USB CDC transport and TX serialization are in `App/oscilloscope_usb.c`. Wire protocol constants and structures are in `App/oscilloscope_protocol.h`.

## Runtime path

ADC1 channel 8 is triggered by TIM2 TRGO and transfers 1,000 12-bit samples through circular DMA. Half/full DMA callbacks in `App/oscilloscope_acquisition.c` copy samples into a four-subbuffer ring buffer and notify the main task. The main task in `App/oscolloscope.c` performs trigger search and transmits 1,000-sample captures through USB CDC.

The USB CDC receive callback in `USB_DEVICE/App/usbd_cdc_if.c` forwards received bytes to the USB RX stream buffer. The USB RX task in `App/oscilloscope_usb.c` feeds byte chunks to the state-machine parser in `App/oscilloscope_command_parser.c`. The parser handles fragmented and consecutive command frames, validates length and CRC, and calls the application dispatcher in `App/oscolloscope.c` for valid frames.

## Constraints and practices

- Target the STM32F411 and the board's 25 MHz HSE. ADC input is 0 to 3.3 V; the external frontend performs attenuation, 1.65 V offset, protection, and buffering.
- Rate selection changes TIM2 period and software averaging. Current modes are 2 MSa/s, 1 MSa/s, 100 kSa/s, and 10 kSa/s.
- Preserve ISR/task boundaries: DMA callbacks run in interrupt context; do not add blocking work there. Use the existing task notification and critical-section patterns when touching shared state. The CDC receive callback may only enqueue bytes using `usb_transport_rx_data_from_isr`; keep parsing and command handling in the USB RX task.
- USB CDC transmit is serialized in `App/oscilloscope_usb.c` with a semaphore released by the transmit-complete callback. Send from task context through `usb_transport_send`.
- RX uses a FreeRTOS stream buffer, so USB packet boundaries are not command boundaries. Keep the parser able to handle frames split across reads and multiple frames in one read. On stream-buffer overflow, the transport counts dropped bytes and resets parser state; preserve that recovery behavior if changing the RX handoff.
- Keep wire protocol fields, command payload sizes, and CRC behavior synchronized with `stm32scopeUI/SamplingDeviceProtocol.h` and `SamplingDevice.cpp`. Incoming sample-rate commands carry a one-byte enum; the four-byte sampling period is in the response.
- Preserve CubeMX-generated structure and user-code regions. Firmware project metadata is for STM32CubeIDE; no dedicated automated test suite is present in the checkout.

## Git

This directory is a Git submodule.

- Do not create commits unless explicitly requested by the user.
- Make source changes only in this repository.
- The parent repository tracks this submodule by commit SHA.
- Do not stage or commit changes in the parent repository automatically.
- Updating the parent repository's submodule pointer is optional and must only be done when explicitly requested.
- Before any Git operation that changes repository state, inspect the current branch and working-tree status.
