#include "questions.h"
#include "math.h"
#include "oled.h"
#include "race_timer.h"
#include "timer.h"
extern uint8_t Digtal;
#define WHITE_ODM   800
#define MAX_CIRCLES 4
float entry_angles[MAX_CIRCLES];
float exit_angles[MAX_CIRCLES];
float object_angle = 0;                    //The target heading_Angle of the car movement(车辆运动的目标航向角)
float Angle_error = 0;
int current_angle = 0;
volatile int odometry_sum = 0;                      //Odometer value(里程计数值)
float first_angle = 0;
int encoder_odometry_flag = 0;
volatile int PID_Value = 0;

//The second level question state definition
#define  Q2_STATE_1   1
#define  Q2_STATE_2   2
#define  Q2_STATE_3   3
#define  Q2_STATE_4   4
#define  Q2_STATE_5   5
#define  Q3_STATE_1   1
#define  Q3_STATE_2   2
#define  Q3_STATE_3   3
#define  Q3_STATE_4   4
#define  Q3_STATE_5   5
#define  Q3_STATE_6   6
#define  Q3_STATE_7   7
volatile struct state_machine State_Machine;

int q1_first_flag = 0;
int q2_first_flag = 0;
int q3_first_flag = 0;
int q4_first_flag = 0;
int q4_circle_num = 0;
int a=0;

void State_Machine_init(void)
{
	State_Machine.Main_State = STOP_STATE;
	State_Machine.Q1_State = STOP_STATE;
	State_Machine.Q2_State = STOP_STATE;
	State_Machine.Q3_State = STOP_STATE;
	State_Machine.Q4_State = STOP_STATE;
}


void Question_Task_1(void)
{
    static uint32_t last_displayed_sec = 0;
    static int stopped = 0;

    if (q1_first_flag == 0)
    {
        RaceTimer_Start();
        OLED_Clear();
        OLED_DisPlay_On();
        last_displayed_sec = 0;
        stopped = 0;
        q1_first_flag = 1;
    }

    // 已经停车: 保持电机停转, OLED冻结不动
    if (stopped)
    {
        Motion_Car_Control(0, 0, 0);
        return;
    }

    uint32_t seconds = RaceTimer_GetSeconds();

    // 每秒更新一次OLED (单次I2C刷新, 不阻塞巡线)
    if (seconds != last_displayed_sec)
    {
        last_displayed_sec = seconds;
        OLED_ShowNum(40, 20, seconds, 2, 16, 1);
        OLED_ShowString(72, 20, (u8 *)"s", 16, 1);
        OLED_RefreshPages(2, 4);  // 只刷计数器区域(y=20~35, 页2~4)
    }

    // 10秒后才检查8路全黑停止条件, 10秒内只循迹不检查
    if (seconds >= 15)
    {
        int black_cnt = 0;
        for (int i = 0; i < 8; i++)
        {
            if (((Digtal >> i) & 0x01) == 0)  // 0 = 检测到黑线
                black_cnt++;
        }
        if (black_cnt >= 7)  // 8路全黑才停止
        {
            stopped = 1;
            Motion_Car_Control(0, 0, 0);
            return;
        }
    }

    LineWalking();


}



void Question_Task_2(void)
{
    static uint32_t start_time = 0;

    if (q2_first_flag == 0)
    {
        start_time = Get_Time();  // 记录起始时间 (ms)
        q2_first_flag = 1;
    }

    float elapsed_s = (Get_Time() - start_time) / 1000.0f;  // 已过秒数
    int16_t current_speed;

    if (elapsed_s < 8.0f)
    {
        // 匀加速阶段: 0 + 60*t (mm/s), 0.06m/s² = 60mm/s², 从0开始
        current_speed = (int16_t)(55.0f * elapsed_s);
    }
    else
    {
        // 8s后保持最终速度: 58*8 =464 mm/s
        current_speed = 440;
    }

    LineWalking_Speed(current_speed);
}


void Question_Task_3(void)
{
    static uint32_t start_time = 0;

    if (q3_first_flag == 0)
    {
        start_time = Get_Time();  // 记录起始时间 (ms)
        q3_first_flag = 1;
    }

    float elapsed_s = (Get_Time() - start_time) / 1000.0f;  // 已过秒数
    int16_t current_speed;
    // a = 0.04 m/s² = 40 mm/s², 目标速度 280 mm/s, 加速阶段 7s
    if (elapsed_s < 7.0f)
    {
        current_speed = (int16_t)(38.0f * elapsed_s);
    }
    else
    {
        current_speed = 266;
    }

    LineWalking_Speed(current_speed);
}

void Question_Task_4(void)
{
	LineWalking();//开始八路巡线  Starting eight-way patrols.
}
//void Question_Task_3(void)
//{
//	if(q3_first_flag == 0)
//	{
//		//记录第一次发车的角度	Record the angle of the first departure
//		first_angle = calibratedYaw;
//		//声光提示	Sound and light prompts
//		bee_time = 300;
//		//开始问题3的小状态机	Start the small state machine of problem 3
//		State_Machine.Q3_State = Q3_STATE_1;
//		q3_first_flag = 1;
//	}
//	if(State_Machine.Q3_State == Q3_STATE_1)
//	{		
//		//设定斜切目标角度	Set the beveled target angle
//		object_angle = navigetion_0_360_limit(first_angle + 55);	
//		//开始计算里程数	Start calculating mileage
//		encoder_odometry_flag = 1;
//		Angle_error = get_minor_arc(object_angle,calibratedYaw);
//        //Motion_Yaw_Calc(Angle_error);
//		 PID_Value = Dir_PID(Angle_error);
//     Motion_Car_Control(300,0,PID_Value);
//        
//		if(odometry_sum >= WHITE_ODM)   
//		{
//			//if(fabs(calibratedYaw-first_angle)<=20)
//			//进入问题3的下一个状态	Enter the next state of question 3
//			State_Machine.Q3_State = Q3_STATE_2;		
//		  odometry_sum=0;
//		  encoder_odometry_flag = 0;
//		 }
//	}
//	else if(State_Machine.Q3_State == Q3_STATE_2)   //问题3的状态2(左转灰度循迹)	State 2 of question 3 (left turn grayscale tracking)
//	{
//		
//			Angle_error = get_minor_arc(first_angle,calibratedYaw);
//       //Motion_Yaw_Calc(Angle_error);
//		  PID_Value = Dir_PID(Angle_error);
//      Motion_Car_Control(300,0,PID_Value);

//		//检测到白线，同时角度在设定的范围内时，进入下一个状态	When the white line is detected and the angle is within the set range, it enters the next state
//		if(LineCheck() == BLACK)
//		{
//			encoder_odometry_flag = 1;
//			LineWalking();
//			bee_time = 300;
//		}
//			if(odometry_sum>500&&(LineCheck() == WHITE))
//			{
//			odometry_sum=0;
//		  encoder_odometry_flag = 0;
//			bee_time=300;
//			State_Machine.Q3_State = Q3_STATE_3;
//				
//			//Motion_Yaw_Calc(-10);
//		
//			}
//				
//	}
//	else if(State_Machine.Q3_State == Q3_STATE_3)
//	{
//			Angle_error = get_minor_arc(first_angle+180,calibratedYaw);
//        //Motion_Yaw_Calc(Angle_error);
//			PID_Value = Dir_PID(Angle_error);
//			 Motion_Car_Control(300,0,PID_Value);
//			//if((calibratedYaw-first_angle<190)&&(calibratedYaw-first_angle>170))
//			
//				State_Machine.Q3_State = Q3_STATE_4;
//			 odometry_sum=0;
//		
//	}
//	else if(State_Machine.Q3_State == Q3_STATE_4)
//	{
//		//Motion_Car_Control(300,0,0);
//		//设定斜切目标角度	Set the beveled target angle
//		object_angle =navigetion_0_360_limit(first_angle + 135);
//		
//        //开始计算里程数	Start calculating mileage
//		encoder_odometry_flag = 1;
//		Angle_error = get_minor_arc(object_angle,calibratedYaw);
//    PID_Value = Dir_PID(Angle_error);
//    Motion_Car_Control(300,0,PID_Value);
//		//Motion_Yaw_Calc(Angle_error);
//		//检测到黑线，并且里程计数值大于等于WHITE_ODM时进入下一个状态	When the black line is detected and the mileage count value is greater than or equal to WHITE_ODM, enters the next state
//		if(odometry_sum >= WHITE_ODM)
//		{
//		object_angle = navigetion_0_360_limit(first_angle+180);	
//		Angle_error = get_minor_arc(object_angle,calibratedYaw);
//		 PID_Value = Dir_PID(Angle_error);
//     Motion_Car_Control(300,0,PID_Value);
//			State_Machine.Q3_State = Q3_STATE_5;
//		}
//	}
//	
//	else if(State_Machine.Q3_State == Q3_STATE_5)
//	{
//		
//		//if((fabs(calibratedYaw-first_angle)<=185&&fabs(calibratedYaw-first_angle)>=175)&&LineCheck()==BLACK) 
//		if(LineCheck()==BLACK)  	
//			{	
//	  //Motion_Yaw_Calc(10);
//			LineWalking();
//			bee_time = 300;	
//			encoder_odometry_flag = 0;
//			odometry_sum = 0;
//		  State_Machine.Q3_State = Q3_STATE_6;
//		//停止计算里程数并清零	Stop calculating mileage and clear
//			}
//	}
//	else if(State_Machine.Q3_State==Q3_STATE_6)
//		{

//		//检测到白线，同时角度在设定的范围内时，进入下一个状态	When the white line is detected and the angle is within the set range, it enters the next state
//		if( LineCheck() == WHITE)
//		{
//		object_angle = navigetion_0_360_limit(first_angle);	
//		Angle_error = get_minor_arc(object_angle,calibratedYaw);
//		PID_Value = Dir_PID(Angle_error);
//    Motion_Car_Control(0,0,PID_Value);
//		bee_time = 300;
//		State_Machine.Q3_State = Q3_STATE_7;
//		}
//	}
//	else
//	{
//		//Motion_Car_Control(0,0,0);
//		//退出当前题目	Exit the current question
//		State_Machine.Q3_State = STOP_STATE;
//		State_Machine.Main_State = STOP_STATE;
//		//问题3的运行标志位清零	The running flag bit of question 3 is cleared
//		q3_first_flag = 0;
//	}
//}



//void Question_Task_4(void)
//{
//	
//}
