#ifndef PWM_H
#define PWM_H

void initPwm();
void setupPwm(int pin, int freq, int bits);
void setPwm(int pin, int value);
void setLevel(int pin, int value);
void setMicro(int pin, int value);

#endif
