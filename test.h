/*
 * test.h
 *
 *  Created on: 2026Äê3ÔÂ18ÈÕ
 *      Author: 22051
 */

#ifndef CODE_TEST_H_
#define CODE_TEST_H_

typedef enum
{
    SIM_IDLE = 0,
    SIM_STRAIGHT_1,
    SIM_TURN_1,
    SIM_STOP_HOLD
} Sim_Mode;
typedef enum
{
    AVOID_IDLE = 0,
    AVOID_STRAIGHT_1,
    AVOID_OUT,
    AVOID_BACK,
    AVOID_STRAIGHT_2,
    AVOID_STOP_HOLD
} Avoid_Mode;

void Test_Motor_Speed(void);
float Test_Encoder_To_Speed(void);
void Sim_Stop_Car(void);
void Sim_Set_Cmd(float speed, float yaw_deg);
void Host_Cmd_Sim_Task(void);
void Host_Cmd_Sim_Avoid_Task(void);

#endif /* CODE_TEST_H_ */
