#include "main.h"
#include "cmsis_os.h"
#include "stm32_log.h"
#include "hal_adc.h"

uint32_t raw_vbus = 0;
float vbus	= 0.0f;
void StartTask02(void *argument)
{

  for(;;)
  {
    osDelay(1);
    log_handler();
    vbus = adc_to_vbus(raw_vbus);
  }
}
