#include "HBridge.h"
#include <xc.h>
void InitHB(void)
{
    // Set RD4 and RD5 as outputs
    TRISDbits.TRISD4 = 0; //Positive
    TRISDbits.TRISD5 = 0; //Negative
    TRISDbits.TRISD6 = 0; //Positive (Front)
    TRISDbits.TRISD7 = 0; //Negative
    
    LATDbits.LATD4 = 0;
    LATDbits.LATD5 = 0;
    LATDbits.LATD6 = 0;
    LATDbits.LATD7 = 0;
        
    /*
    PWM2CPRE = 0; // pre = 1
    PWM2CLK = 0b00011; //FOSC = oscillator frequency 1MHz
    PWM2PR = 99; //period register 20 ms -> motor dependent
    PWM2S1P1 = 0;//Duty cycle 1 ms minimum -> motor dependent
    PWM2S1P2 = 0;//Duty cycle 1 ms minimum -> motor dependent   
    PWM2S1CFGbits.MODE = 0;//alignment of PWM to the left
    PWM2CONbits.EN = 1;// to activate PWM
    // Configure RD4 as output
    TRISDbits.TRISD4 = 0;
    RD4PPS = 0x1A; // PWM2S1P1 - Peripheral Pin Select   
    TRISDbits.TRISD5 = 0;
    RD5PPS = 0x1B  ; // PWM2S1P2 - Peripheral Pin Select
    PWM2CONbits.LD = 1;
    */
}

void idleHB(void)
{
    LATDbits.LATD4 = 0;
    LATDbits.LATD5 = 0;
    LATDbits.LATD6 = 0;
    LATDbits.LATD7 = 0;
    
}

void FrontHB(void)
{
    LATDbits.LATD4 = 1; //Front Left
    LATDbits.LATD5 = 0; //Back Left
    LATDbits.LATD6 = 0; // Back Right
    LATDbits.LATD7 = 1; //Front Right
    
}

void BackHB(void)
{
    LATDbits.LATD4 = 0; //Front Left
    LATDbits.LATD5 = 1; //Back Left
    LATDbits.LATD6 = 1; // Back Right
    LATDbits.LATD7 = 0; //Front Right
   
}

void RightHB(void)
{
    LATDbits.LATD4 = 0; //Front Left
    LATDbits.LATD5 = 1; //Back Left
    LATDbits.LATD6 = 0; // Back Right
    LATDbits.LATD7 = 1; //Front Right
}

void LeftHB(void)
{
    LATDbits.LATD4 = 1; //Front Left
    LATDbits.LATD5 = 0; //Back Left
    LATDbits.LATD6 = 1; // Back Right
    LATDbits.LATD7 = 0; //Front Right
   
}


