/* 
 * File:   PWM.h
 * Author: Student
 *
 * Created on March 19, 2026, 7:58 PM
 */

#ifndef PWM_H
#define	PWM_H
#include <xc.h>


#ifdef	__cplusplus
extern "C" {
#endif


void PWM16_Init(void);
void PWM16_SetDutyServo(unsigned int pulseWidth1,unsigned int pulseWidth2);
void TargetUp(void);
void TargetDown(void);


#ifdef	__cplusplus
}
#endif

#endif	/* PWM_H */

