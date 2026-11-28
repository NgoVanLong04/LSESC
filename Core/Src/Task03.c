#include "main.h"
#include "cmsis_os.h"

void StartTask03(void *argument)
{

  for(;;)
  {
    osDelay(1);
    if(HAL_GPIO_ReadPin(NFAULT_GPIO_Port, NFAULT_Pin) == GPIO_PIN_RESET){
    	__NOP();
    }
  }
}
