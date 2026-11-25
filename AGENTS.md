# Firmware instructions

## Component

STM32F411 firmware in C, built around STM32 HAL, CubeMX configuration, FreeRTOS, and the STM32 USB Device CDC stack. Application acquisition, trigger search, message construction, and command handling are in `App/oscolloscope.c`; protocol constants and structures are in `App/oscilloscope_protocol.h`.

## Runtime path

ADC1 channel 8 is triggered by TIM2 TRGO and transfers 1,000 12-bit samples through circular DMA. Half/full DMA callbacks copy samples into a four-subbuffer ring buffer and notify the main task. The main task performs trigger search and transmits 1,000-sample captures through USB CDC. A separate task handles host commands.

## Constraints and practices

- Target the STM32F411 and the board's 25 MHz HSE. ADC input is 0 to 3.3 V; the external frontend performs attenuation, 1.65 V offset, protection, and buffering.
- Rate selection changes TIM2 period and software averaging. Current modes are 2 MSa/s, 1 MSa/s, 100 kSa/s, and 10 kSa/s.
- Preserve ISR/task boundaries: DMA callbacks run in interrupt context; do not add blocking work there. Use the existing task notification and critical-section patterns when touching shared state.
- USB CDC transmit is serialized using `g_usb_ready`; command reception has a fixed buffer and packet-based handoff. Reassess buffer sizing and packet boundaries if changing protocol messages.
- Keep protocol fields and command CRC behavior synchronized with `stm32scopeUI/SamplingDeviceProtocol.h` and `SamplingDevice.cpp`.
- Preserve CubeMX-generated structure and user-code regions. Firmware project metadata is for STM32CubeIDE; no dedicated automated test suite is present in the checkout.

## Git

This directory is a Git submodule.

- Do not create commits unless explicitly requested by the user.
- Make source changes only in this repository.
- The parent repository tracks this submodule by commit SHA.
- Do not stage or commit changes in the parent repository automatically.
- Updating the parent repository's submodule pointer is optional and must only be done when explicitly requested.
- Before any Git operation that changes repository state, inspect the current branch and working-tree status.
