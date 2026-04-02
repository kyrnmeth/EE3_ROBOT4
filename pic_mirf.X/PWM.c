#include "PWM.h"
void PWM16_Init(void)
{
    PWM1CPRE = 64; // pre = 128
    PWM1CLK = 0b00010; //FOSC
    PWM1PR = 19999; //period register 20 ms -> motor dependent
    PWM1S1P1 = 1500;//Duty cycle 1 ms minimum -> motor dependent
    PWM1S1P2 = 500;//Duty cycle 1 ms minimum -> motor dependent
    
    //350
    //1150
    //1100
    //650
        
    PWM1S1CFGbits.MODE = 0;//alignment of PWM to the left
    PWM1CONbits.EN = 1;// to activate PWM
    
    // Configure RF6 as output
    TRISFbits.TRISF6 = 0;
    RF6PPS = 0x18; // PWM1S1P1 180°
    
    TRISFbits.TRISF7 = 0;
    RF7PPS = 0x19; // PWM1S1P2 300°
    PWM1CONbits.LD = 1;
}

void PWM16_SetDutyServo(unsigned int pulseWidth1,unsigned int pulseWidth2)
{
    PWM1S1P1 = pulseWidth1;
    PWM1S1P2 = pulseWidth2;
    PWM1CONbits.LD = 1;
}

void TargetUp(void){    
    PWM16_SetDutyServo(500,1500); //180°
}

void TargetDown(void){
    PWM16_SetDutyServo(1500,900); //0°
}

