/* ========================================
 * Fully working code:
 * PWM      :
 * Encoder  :
 * ADC      :
 * USB      : port displays speed and position.
 * CMD: "PW xx"
 * Copyright Univ of Auckland, 2016
 * All Rights Reserved
 * UNPUBLISHED, LICENSED SOFTWARE.
 * CONFIDENTIAL AND PROPRIETARY INFORMATION
 * WHICH IS THE PROPERTY OF Univ of Auckland.
 * ========================================
*/
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <project.h>
#include <stdbool.h>
//* ========================================
#include "defines.h"
#include "vars.h"
//* ========================================
#include "map.h"
#include "pathfinding.h"
void usbPutString(char *s);
void usbPutChar(char c);
void handle_usb();
void robotSetMotorSpeed(int speed_mm, int motor);
void robotTurn(int direction);
void robotStraight(int distance_mm, int speed_mm);
void sensorLogic();
void robotExecute();
void robotAdjust(int direction);
void algoCheck();
void forwardAdjust(int direction);
bool forwardAdjustFlag = false;
volatile int adc_results[6];
volatile int adc_values[6];
volatile int motor1_speed = 0, motor2_speed = 0, m1_rps, m2_rps, m1_count, m2_count, m1_mm_sec = 0, m2_mm_sec = 0,period, set_speed = 0, discounter, mm_distance, m1TotalCount, m2TotalCount;
float d_temp1 = 0 , i_temp1 = 0, pwm_temp1 = 0;//old motor value, accumulated integral value, pwm
float d_temp2 = 0 , i_temp2 = 0, pwm_temp2 = 0;
int instructions[100];
int instructionCount = 0;
int robotInstruction = 0;
int foodCount = 0;
int distTileY = 96; // 9cm
int distTileX = 145; // 13cm
int finalDistance;
int finalJunctionFlag = 0;
int finalInstruction;
int curInstruction;
volatile int timerCounter = 0;
//volatile int encoderCount = 0;
struct Node foods[5];
const float kp = 0.01;
const float ki = 0.01;
const float kd = 0.001;
//* ========================================

//ADC getter
/*
CY_ISR(isr_eoc)
{
    uint16 adc_values[6];
    adc_values[0] = ADC_GetResult16(0);
    adc_values[1] = ADC_GetResult16(1);
    adc_values[2] = ADC_GetResult16(2);
    adc_values[3] = ADC_GetResult16(3);
    adc_values[4] = ADC_GetResult16(4);
    adc_values[5] = ADC_GetResult16(5);
    for(int i = 0; i<6; i++){
        if(adc_values[i] >= 15){
            adc_results[i] = true;
        }
        else{
            adc_results[i] = false;
        }
    }
}*/

int finalDistanceCalc() {
     //xOrY = direction;
    // xOrY == UP/Down -> moving Y
    // xOrY == left/right -> moving X
    //finalDistnace = finalJunctStep * distTile(X/Y)
    // if encoderCount >= finalDistance then run next 
    if (direction == FACING_UP || direction == FACING_DOWN) {
        // moving Y
        if (finalInstruction == TURN_LEFT || finalInstruction == TURN_RIGHT || finalInstruction == TURN_AROUND) {
         return finalJunctStep * distTileY - 75;   
        } else {
            return finalJunctStep * distTileY + 35;
        }
    } else { // moving X
        if (finalInstruction == TURN_LEFT || finalInstruction == TURN_RIGHT || finalInstruction == TURN_AROUND) {
            return finalJunctStep * distTileX - 85;
        } else {
        return finalJunctStep * distTileX +35;   
        }
    }
}

void getADCResult(){
    //int adc_values[6];
    adc_values[0] = ADC_GetResult16(0);
    adc_values[1] = ADC_GetResult16(1);
    adc_values[2] = ADC_GetResult16(2);
    adc_values[3] = ADC_GetResult16(3);
    adc_values[4] = ADC_GetResult16(4);
    adc_values[5] = ADC_GetResult16(5);
   
    if(adc_values[0] >= 15){
            adc_results[0] = 1;
        }
        else{
            adc_results[0] = 0;
        }
       
    if(adc_values[1] >= 15){
            adc_results[1] = 1;
        }
        else{
            adc_results[1] = 0;
        }
   
    if(adc_values[2] >= 15){
            adc_results[2] = 1;
        }
        else{
            adc_results[2] = 0;
        }
       
    if(adc_values[3] >= 15){
            adc_results[3] = 1;
        }
        else{
            adc_results[3] = 0;
        }
   
        if(adc_values[4] >= 15){
            adc_results[4] = 1;
        }
        else{
            adc_results[4] = 0;
        }
       
    if(adc_values[5] >= 15){
            adc_results[5] = 1;
        }
        else{
            adc_results[5] = 0;
        }
}





CY_ISR(isr_TS)
{
    period = Timer_TS_ReadPeriod();
    //ADC_StartConvert();
    m1_count = QuadDec_M1_GetCounter();
    m2_count = QuadDec_M2_GetCounter();
    if(timerCounter >= 3){
        
    
        m1TotalCount  += m1_count;
        m2TotalCount  += m2_count;
        m1_rps = -m1_count*1000/(228*3*((float)period/100000));
        m2_rps = m2_count*1000/(228*3*((float)period/100000)); // divided by 57*4 as the quad dec is set to 4x to convert encoder count to number of rotations
        m1_mm_sec = m1_rps * ((float)204/1000); //rps multiplied by circumference to get speed in mm/sec, diameter is 65 mm, circumference = 204mm
        m2_mm_sec = m2_rps * ((float)204/1000);
        QuadDec_M1_SetCounter(0);
        QuadDec_M2_SetCounter(0);
        timerCounter = 0;
    }
    getADCResult();
    timerCounter++;
    
    Timer_TS_ReadStatusRegister();
}







int main()
{
   

// --------------------------------    
// ----- INITIALIZATIONS ----------
    CYGlobalIntEnable;

// ------USB SETUP ----------------    
#ifdef USE_USB    
    USBUART_Start(0,USBUART_5V_OPERATION);
#endif        
       
    RF_BT_SELECT_Write(0);

    ADC_Start();
    ADC_IRQ_Enable();
    ADC_StartConvert();
    Timer_TS_Start();
    isr_TS_StartEx(isr_TS);
    //isr_eoc_StartEx(isr_eoc);
    QuadDec_M1_Start();
    QuadDec_M2_Start();
    Timer_TS_WritePeriod(1000);
    PWM_1_Start();
    PWM_2_Start();
    motor1_speed = 0;
    motor2_speed = 0;
    set_speed = 130;
    m1TotalCount = 0;
    m2TotalCount = 0;
    
    
    
    //Manual instruction set CHANGE IN ACTUAL

    //getADCResult();
    
    direction = FACING_UP;
    initialDirection = FACING_UP;
    
    processFoodPoints();
    foods[0] = food1;
    foods[1] = food2;
    foods[2] = food3;
    foods[3] = food4;
    foods[4] = food5;
    dijkstra(map, start_position, food1);
    finalDistance = finalDistanceCalc();
    
    // if encoderCount >= finalDistance then run next 
    foodCount++;
    instructionCount++;
    // make it move to food 1
    //dijkstra(map, food1, food2);
    // ...
    //dijkstra(map, food4, food5);
    
    
    getADCResult();

    for(;;)
    {  
       
        /*for(int i = 0; i<9; i++){
            int adc_voltage = ADC_CountsTo_mVolts(adc_results[i]);
            sprintf(displaystring, "%d mV\n\r", adc_voltage); //sprintf converts number to string
            usbPutString(displaystring);
        }*/
       
        //Gets adc result for use stored in gobal variables stored in adc_results[0...6]
        //getADCResult();
       
      
        
        /*sprintf(displaystring, "light on 0 %d || %d \n\r", adc_values[0], adc_results[0]);
        usbPutString(displaystring);    
        sprintf(displaystring, "light on 1 %d || %d \n\r", adc_values[1] , adc_results[1]);
        usbPutString(displaystring);
        sprintf(displaystring, "light on 2 %d || %d\n\r", adc_values[2] , adc_results[2]);
        usbPutString(displaystring);
        sprintf(displaystring, "light on 3 %d || %d \n\r", adc_values[3], adc_results[3]);
        usbPutString(displaystring);
        sprintf(displaystring, "light on 4 %d || %d \n\r", adc_values[4], adc_results[4]);
        usbPutString(displaystring);
        sprintf(displaystring, "light on 5 %d || %d \n\r", adc_values[5], adc_results[5]);
        usbPutString(displaystring);*/
        
        //ADC Results test
       
        

       if (((m1TotalCount >= finalDistance)||(m2TotalCount >= finalDistance)) && finalJunctionFlag == 1) {
            // next dijkstra, clear flag
            algoCheck();
        };
        //Path logic
        //If straight line, follow motor speed, if 1 and 2 on then turn right, 2 and 3 on then turn left if 1 and
           
         sensorLogic();
         robotSetMotorSpeed(motor1_speed, 1);
         robotSetMotorSpeed(motor2_speed, 2);
         CyDelay(10);
        /*
         sprintf(displaystring, "%d m1 speed\n\r", m1_mm_sec);
         usbPutString(displaystring);
         sprintf(displaystring, "%d m1 rps\n\r", m1_rps);
         usbPutString(displaystring);
         sprintf(displaystring, "%d m2 speed\n\r", m2_mm_sec);
         usbPutString(displaystring);
         sprintf(displaystring, "%d m2 rps\n\r", m2_rps);
         usbPutString(displaystring);
         sprintf(displaystring, "%d \n\r", m1_count);
         usbPutString(displaystring);
         sprintf(displaystring, "pwm1 comp %d\n\r", PWM_1_ReadCompare());
         usbPutString(displaystring);
         sprintf(displaystring, "pwm2 comp %d\n\r", PWM_2_ReadCompare());
         usbPutString(displaystring);
         */
        //handle_usb();
        if (flag_KB_string == 1)
        {
            usbPutString(line);
            flag_KB_string = 0;
        }
       
    }  
   
   
}
void sensorLogic(){
    /*robotInstruction:  0 = straight
                         1 = left
                         2 = right
                         3 = adjust left
                         4 = adjust right
                         5 = stop
    */
    
    
        /*if(!adc_results[0] && !adc_results[1] && !adc_results[2] && !adc_results[3] && !adc_results[4] && !adc_results[5]){
            //sprintf(displaystring, "all off\n\r");
            //usbPutString(displaystring);
            //motor1_speed = 0;
            //motor2_speed = 0;
            algoCheck();
        }*/
        curInstruction = junctArray[instructionCount];
        if(!adc_results[3]){
                //turn right
                //sprintf(displaystring, "turn right\n\r");
                //usbPutString(displaystring);
                //robotTurn(1);
                 if(curInstruction != TURN_LEFT){
                    algoCheck();
                }else if((curInstruction != TURN_RIGHT) && !adc_results[5]){
                    algoCheck();
                }
                //algoCheck();
                //PWM_2_WriteCompare(128);
        }
        else if(!adc_results[5]){
                //turn left
                //sprintf(displaystring, "turn left\n\r");
                //usbPutString(displaystring);
                //robotTurn(0);
                if(curInstruction != TURN_RIGHT){
                    algoCheck();
                }
                //algoCheck();
                //PWM_1_WriteCompare(128);

        }
        else if(!adc_results[1] && !adc_results[4]){
            //go straight
                //sprintf(displaystring, "straight\n\r");
                //usbPutString(displaystring);
                motor1_speed = set_speed;
                motor2_speed = set_speed;
        }else if(!adc_results[5] && !adc_results[4]){
        
            algoCheck();
           
        }else if(!adc_results[3] && !adc_results[4]){
            algoCheck();
        }else if(!adc_results[0]){
            //right sensor detected line, we want to adjust right 
           
            robotAdjust(1);
        

        }else if(!adc_results[2]){
            robotAdjust(2);
            
        }
        else{
            //sprintf(displaystring, "something else");
            //usbPutString(displaystring);
            motor1_speed = set_speed;
            motor2_speed = set_speed;
        }
}

void algoCheck(){
    
    curInstruction = junctArray[instructionCount];
    

    //Calls Dkystra instruction once ends
    if(curInstruction < 0){
        robotSetMotorSpeed(0, 1);
        robotSetMotorSpeed(0, 2);
        instructionCount = 0;
        CyDelay(1000);
        dijkstra(map, foods[foodCount-1], foods[foodCount]);
        
        finalJunctionFlag = 0;
        curInstruction = junctArray[instructionCount];
        foodCount++;
    }
    
    if (junctArray[instructionCount + 1] == -1) {
        finalInstruction = junctArray[instructionCount];
        finalDistance = finalDistanceCalc();
        finalJunctionFlag = 1;
    }
    
    robotTurn(curInstruction);
    m1TotalCount = 0;
    m2TotalCount = 0;

    instructionCount++;
}

void forwardAdjust(int direction){
    {
    //1 == left, 2 == right
    //whichever side it hits, it pivots to until middle sensor is on line, 
    //pivots the opposite way until back middle is on line
    //if detects line in top left

    forwardAdjustFlag = false;
    if(direction == 1){
    while (true)
    {
        //getADCResult();
        robotSetMotorSpeed(0, 1);
        robotSetMotorSpeed(70, 2);
        if (adc_results[5] == 0)
        {
        while (true)
        {
            //getADCResult();
            robotSetMotorSpeed(70, 1);
            robotSetMotorSpeed(0, 2);
            if (adc_results[1] == 0)
            {
                CyDelay(10);
                robotSetMotorSpeed(0, 1);
                robotSetMotorSpeed(0, 2);
                CyDelay(10);
                return;
            }
            }
        }
    }
    }
    else if(direction == 2){
            while (true)
    {
        //getADCResult();
        robotSetMotorSpeed(70, 1);
        robotSetMotorSpeed(0, 2);
        if (adc_results[3] == 0)
        {
        while (true)
        {
            //getADCResult();
            robotSetMotorSpeed(0, 1);
            robotSetMotorSpeed(70, 2);
            if (adc_results[1] == 0)
            {
                CyDelay(10);
                robotSetMotorSpeed(0, 1);
                robotSetMotorSpeed(0, 2);
                CyDelay(10);
                
                return;
            }
            }
        }
        }
    }
    }
   
    
}


void robotAdjust(int direction){
    //1 == left adjust 2 == right
    if(direction == 1){
        while(true){
            //getADCResult();
            robotSetMotorSpeed(180,2);
            robotSetMotorSpeed(5,1);
            CyDelay(10);
            if(!adc_results[4]){
                robotSetMotorSpeed(set_speed,1);
                robotSetMotorSpeed(set_speed,2);
                break;
            }if((!adc_results[3]) || (!adc_results[5])){
                //turn right
                break;
            }
            if (((m1TotalCount >= finalDistance)||(m2TotalCount >= finalDistance)) && finalJunctionFlag == 1) {
            // next dijkstra, clear flag
            algoCheck();
        };
        }
    }else if(direction == 2){
        while(true){
            //getADCResult();
            robotSetMotorSpeed(180,1);
            robotSetMotorSpeed(5,2);
            CyDelay(10);
            if(!adc_results[4]){
                robotSetMotorSpeed(set_speed,1);
                robotSetMotorSpeed(set_speed,2);
                break;
            }if((!adc_results[3]) || (!adc_results[5])){
                //turn right
                break;
            }
            if (((m1TotalCount >= finalDistance)||(m2TotalCount >= finalDistance)) && finalJunctionFlag == 1) {
            // next dijkstra, clear flag
            algoCheck();
        };
        }
    }
    
  }


void robotSetMotorSpeed(int speed_mm, int motor){
    float iMax = 100;       // Used to prevent integral wind-up
    float iMin = -100;  // Used to prevent integral wind-up
    int Err_Value;        // Holds the calculated Error value
    float P_Term;               // Holds the calculated Proportional value
    float I_Term;               // Holds the calculated Integral value
    float D_Term;               // Holds the calculated Differential value
    int new_current_motor_speed;
    int PWM_Duty; // Holds the new PWM value
    int abs_speed_mm = abs(speed_mm);

    if(motor == 1){
    if(abs_speed_mm == 0){
        PWM_1_WriteCompare(128);
        return;
    }
    new_current_motor_speed = m1_mm_sec;
    
    Err_Value = (-abs_speed_mm - new_current_motor_speed);
    //sprintf(displaystring, "error val 1 %d\n\r", Err_Value);
    //usbPutString(displaystring);
    P_Term = kp * Err_Value;
    i_temp1 += Err_Value;
    if(i_temp1 > iMax){
        i_temp1 = iMax;
    }
    else if(i_temp1 < iMin){
        i_temp1 = iMin;
    }
    
    I_Term = ki * i_temp1;
    D_Term = kd * (d_temp1 - Err_Value);
    d_temp1 = Err_Value;
    
    PWM_Duty = pwm_temp1 - (P_Term + I_Term + D_Term);
    if(PWM_Duty > 100){
        PWM_Duty = 100;
    }
    else if(PWM_Duty < 25){
        PWM_Duty = 25;
    }
    //sprintf(displaystring, "pwm duty1 %d\n\r", PWM_Duty);
    //usbPutString(displaystring);
    PWM_1_WriteCompare(128 - PWM_Duty);
    pwm_temp1 = PWM_Duty;
    }
    else{
        if(abs_speed_mm == 0){
            PWM_2_WriteCompare(128);
            return;
        }

        new_current_motor_speed = m2_mm_sec;
    
    Err_Value = (-abs_speed_mm - new_current_motor_speed);
    //sprintf(displaystring, "error val 2 %d\n\r", Err_Value);
    //usbPutString(displaystring);
    P_Term = kp * Err_Value;
    i_temp2 += Err_Value;
    if(i_temp2 > iMax){
        i_temp2 = iMax;
    }
    else if(i_temp2 < iMin){
        i_temp2 = iMin;
    }
    
    I_Term = ki * i_temp2;
    D_Term = kd * (d_temp2 - Err_Value);
    d_temp1 = Err_Value;
    
    PWM_Duty = pwm_temp2 - (P_Term + I_Term + D_Term);
    if(PWM_Duty > 100){
        PWM_Duty = 100;
    }
    else if(PWM_Duty < 25){
        PWM_Duty = 25;
    }
    //sprintf(displaystring, "pwm duty2 %d\n\r", PWM_Duty);
    //usbPutString(displaystring);
    PWM_2_WriteCompare(128 + PWM_Duty);
    pwm_temp2 = PWM_Duty;
    }
}


       
 

void robotTurn(int direction){
    //the logic for the robot going straight reading the instructions
    if(direction == 0){
        //going straight
        while(true){
                //getADCResult();
                robotSetMotorSpeed(set_speed, 1);
                robotSetMotorSpeed(set_speed, 2);
                CyDelay(10);
                if(adc_results[3] && adc_results[5]){
                    break;
                }
        }
            
    }
    //initiates turn sequence
    else if(direction == 2 || direction == 1){
        while(true){
            //getADCResult();
            //left turn
            if(direction == 1){
                robotSetMotorSpeed(125, 1);
                robotSetMotorSpeed(0, 2);
            }
            if(direction == 2){
                robotSetMotorSpeed(0, 1);
                robotSetMotorSpeed(125, 2);
            }
            //Adds smoothening
            CyDelay(10);
            //checks if middle sensor off line
            if(adc_results[4]==1){
                CyDelay(300);
                break;
            }
        }

        while(true){
            //getADCResult();
            if(direction == 1){
                robotSetMotorSpeed(125, 1);
                robotSetMotorSpeed(0, 2);
            }
            if(direction == 2){
                robotSetMotorSpeed(0, 1);
                robotSetMotorSpeed(125, 2);
            }
            //Adds smootheing
            CyDelay(10);
            //Checks if middle sensor back is on the line 
           
            if(direction == 1 && !adc_results[0]){
                break;
            }else if(direction == 2 && !adc_results[2]){
                break;
            }
            
            /*if(!adc_results[4]){
                
                break;
            }*/
        }
        robotSetMotorSpeed(0, 1);
        robotSetMotorSpeed(0, 2);
        //CyDelay(1000);
    }else if(direction == 3){
        while(true){
        //getADCResult();
        PWM_1_WriteCompare(160);
        PWM_2_WriteCompare(160);
        if(adc_results[4] && adc_results[1]){
            CyDelay(500);
            while(true){
                //getADCResult();
                PWM_1_WriteCompare(160);
                PWM_2_WriteCompare(160);
                if(!adc_results[4] ){
                    PWM_1_WriteCompare(128);
                    PWM_2_WriteCompare(128);
                    robotSetMotorSpeed(0, 1);
                    robotSetMotorSpeed(0, 2);
                    CyDelay(1000);
                    return;
            }
            }
        }
        }
    }
    else{
    robotSetMotorSpeed(0, 1);
    robotSetMotorSpeed(0, 2);
    }
}

//* ========================================
void usbPutString(char *s)
{
// !! Assumes that *s is a string with allocated space >=64 chars    
//  Since USB implementation retricts data packets to 64 chars, this function truncates the
//  length to 62 char (63rd char is a '!')

#ifdef USE_USB    
    while (USBUART_CDCIsReady() == 0);
    s[63]='\0';
    s[62]='!';
    USBUART_PutData((uint8*)s,strlen(s));
#endif
}
//* ========================================
void usbPutChar(char c)
{
#ifdef USE_USB    
    while (USBUART_CDCIsReady() == 0);
    USBUART_PutChar(c);
#endif    
}
//* ========================================
void handle_usb()
{
    // handles input at terminal, echos it back to the terminal
    // turn echo OFF, key emulation: only CR
    // entered string is made available in 'line' and 'flag_KB_string' is set
   
    static uint8 usbStarted = FALSE;
    static uint16 usbBufCount = 0;
    uint8 c;
   

    if (!usbStarted)
    {
        if (USBUART_GetConfiguration())
        {
            USBUART_CDC_Init();
            usbStarted = TRUE;
        }
    }
    else
    {
        if (USBUART_DataIsReady() != 0)
        {  
            c = USBUART_GetChar();

            if ((c == 13) || (c == 10))
            {
//                if (usbBufCount > 0)
               
               
               
               
                {
                    entry[usbBufCount]= '\0';
                    strcpy(line,entry);
                    usbBufCount = 0;
                    flag_KB_string = 1;
                    /*
                    int newNum = atoi(entry);
                    int PWM_period = PWM_1_ReadPeriod();
                    PWM_1_WriteCompare(newNum);
                    sprintf(displaystring,"%i  ", newNum);
                    USBUART_PutString(displaystring);
                    */
                   
                /*if (entry[0] == 'p' && entry[1] == ' ') {
                    // convert rest to number
                    char* num;
                    int i, j;
                    for (i = 2, j = 0; i < (int)strlen(entry); i++, j++) {
                        num[j] = entry[i];
                    }
                    sprintf("%s", num);
                    int newNum = atoi(num);
                    int PWM_period = PWM_1_ReadPeriod();
                    PWM_1_WriteCompare(newNum);
                    sprintf(displaystring,"%i  ", newNum);
                    USBUART_PutString(displaystring);
                }*/
                }
            }
            else
            {
                if (((c == CHAR_BACKSP) || (c == CHAR_DEL) ) && (usbBufCount > 0) )
                    usbBufCount--;
                else
                {
                    if (usbBufCount > (BUF_SIZE-2) ) // one less else strtok triggers a crash
                    {
                       USBUART_PutChar('!');        
                    }
                    else
                        entry[usbBufCount++] = c;  
                }  
            }
        }
    }    
}


/* [] END OF FILE */
