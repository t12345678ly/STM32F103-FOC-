//
// Created by 26875 on 2026/1/2.
//
#ifndef __FOC_H__
#define __FOC_H__

#include "../../iqmath/include/IQmathLib.h"

// 直流母线电压（单位：V）
#define VDC 12.0

extern _iq u_d, u_q, theta;
extern _iq u_alpha, u_beta;
extern _iq u_a, u_b, u_c;
extern _iq t_a, t_b, t_c;

void clarke(void);
void iclarke(void);
void park(void);
void ipark(void);
void svpwm();

#endif
