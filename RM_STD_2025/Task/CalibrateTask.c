#include "CalibrateTask.h"

void Calibrate_Task(void const * argument)
{
  const TickType_t xDelay10ms = pdMS_TO_TICKS( 10UL );
	TickType_t xLastWakeTime;
	xLastWakeTime = xTaskGetTickCount();
  for(;;)
  {
		vTaskDelayUntil(&xLastWakeTime, xDelay10ms);  
  }

}

