#ifndef HALL_COMM_H_
#define HALL_COMM_H_

#include <stdint.h>

extern volatile float g_comm_delay_frac;
extern volatile float g_comm_delay_frac_ccw;
extern volatile uint32_t g_comm_sector_us;
extern volatile uint32_t g_comm_delayed;

void hall_comm_init(void);
void hall_comm_on_edge(int phase, int step);
void hall_comm_refresh(float duty);

#endif
