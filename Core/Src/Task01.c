#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include <stdbool.h>

#include "stm32_log.h"
#include "usbd_cdc_if.h"
#include "hal_adc.h"
#include "foc_control.h"

log_port_ret_t log_port_write(const char *data, uint32_t len)
{
    if (CDC_Transmit_FS((uint8_t *)data, (uint16_t)len) != USBD_OK) {
        return LOG_PORT_BUSY;
    }
    return LOG_PORT_ASYNC;
}

extern uint32_t raw_vbus;
extern bool USB_FloatParser_TakeCommand(float *value);


int status_init, status_calib;
float iq_ref = 0.0f;
float cmd_iq = 0.0f;
int phase_1 = 0, phase_2 = 0;
void StartTask01(void *argument)
{
  HAL_GPIO_WritePin(EN_GATE_GPIO_Port, EN_GATE_Pin, GPIO_PIN_SET);
  osDelay(10);
  MX_USB_DEVICE_Init();

  adc_init(&raw_vbus);
  status_init = foc_init();
  status_calib = foc_prepare(3.0f);

  for(;;)
  {
    osDelay(10);
    if(USB_FloatParser_TakeCommand(&cmd_iq)){
    	iq_ref = cmd_iq >= 0.0f ? cmd_iq : -cmd_iq;
    }
    foc_set_current(iq_ref, 0.0f);

  }
}
