#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include <stdbool.h>


#include "bldc_6step.h"
#include "stm32_log.h"
#include "usbd_cdc_if.h"
#include "hal_adc.h"
#include "hal_timer.h"
#include "as5047p.h"

log_port_ret_t log_port_write(const char *data, uint32_t len)
{
    if (CDC_Transmit_FS((uint8_t *)data, (uint16_t)len) != USBD_OK) {
        return LOG_PORT_BUSY;
    }
    return LOG_PORT_ASYNC;
}

extern uint32_t raw_vbus;
extern bool USB_FloatParser_TakeCommand(float *value);

/* Encoder state, written by the ADC injected ISR (interrupt_handle.c) */
extern volatile float g_mech_angle;

float duty_a;

void StartTask01(void *argument)
{
  HAL_GPIO_WritePin(EN_GATE_GPIO_Port, EN_GATE_Pin, GPIO_PIN_SET);
  osDelay(10);
  MX_USB_DEVICE_Init();

  /* The old hall pins now carry the AS5047P SPI. Must run before the ADC
   * interrupt starts reading the encoder. Not in a critical section: it
   * only touches GPIO and takes ~20 us. */
  as5047p_init();

  taskENTER_CRITICAL();
  adc_init(&raw_vbus);
  bldc_init();			/* all phases Hi-Z until the FOC loop drives them */
  taskEXIT_CRITICAL();

  for(;;)
  {
    osDelay(10);
//    float cmd_duty = 0.0f;
//    if(USB_FloatParser_TakeCommand(&cmd_duty)){
//    	taskENTER_CRITICAL();
//    	duty_a = cmd_duty >= 0.0f ? cmd_duty : -cmd_duty;
//    	g_comm_dir = cmd_duty >= 0 ? 1 : -1;
//		taskEXIT_CRITICAL();
//    }

    /* Turn the rotor by hand: raw must sweep 0..16383 once per turn, errors stay 0 */
    LOGI("ENC", "raw=%u deg=%0.2f par=%lu ef=%lu",
    		(unsigned)g_as5047_raw, g_mech_angle * 57.2957795f,
    		(unsigned long)g_as5047_err_parity, (unsigned long)g_as5047_err_ef);
  }
}
