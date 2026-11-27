#ifndef FOC_CONTROL_H_
#define FOC_CONTROL_H_

int foc_init(void);
void foc_prepare(float i_d_set);
void foc_set_current(float iq, float id);
void foc_itr_handler(float ia, float ib, float ic, float theta);


#endif /* FOC_CONTROL_H_ */
