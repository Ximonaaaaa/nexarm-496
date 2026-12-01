#ifndef __SYSTEM_TASK_HANDLE_H__
#define __SYSTEM_TASK_HANDLE_H__

#include "esp_event.h"
#include "HX_30HM.h"

void register_system_task(esp_event_loop_handle_t *event_loop);
void system_loop_handler(void);

#endif

