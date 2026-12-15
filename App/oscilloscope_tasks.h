/*
 * oscilloscope.h
 *
 *  Created on: 9 May 2026
 *      Author: Ruslan Zynevych
 */

#ifndef OSCILLOSCOPE_TASKS_H_
#define OSCILLOSCOPE_TASKS_H_

#include <stddef.h>
#include <stdint.h>

void main_task_init();
void command_handle_frame(const uint8_t *command);

#endif /* OSCILLOSCOPE_TASKS_H_ */
