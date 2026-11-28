#ifndef BLDC_6STEP_H_
#define BLDC_6STEP_H_

extern volatile int g_comm_offset;
extern volatile int g_comm_reverse;
extern volatile int g_comm_dir;
extern volatile int g_comm_offset_ccw;

int bldc_init(void);
void bldc_all_float(void);
int set_phase(int phase, float duty);

#endif
