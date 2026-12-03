#include "ti_msp_dl_config.h"
#include "delay.h"
#include "usart.h"
#include "app_motor_usart.h"
#include "app_motor.h"
#include "bsp_mpu6050.h"
#include "app_mpu6050.h"
#include "inv_mpu.h"
#include "app_irtracking.h"
#include "key.h"
#include "led.h"
#include "buzzer.h"
#include "task.h"
#include "questions.h"
#include "Filter.h"
#include "oled.h"
//$��ͷ
//#��β
#define MOTOR_TYPE 5   //1:520��� 2:310��� 3:��������TT��� 4:TTֱ�����ٵ�� 5:L��520���
                       //1:520 motor 2:310 motor 3:speed code disc TT motor 4:TT DC reduction motor 5:L type 520 motor

volatile int g_LinePortal_flag = 0;
char buffer[80];

unsigned char Digtal;
unsigned char rx_buff[256]={0};
uint8_t gw_gray_serial_read()
{
	uint8_t ret = 0;
	uint8_t i;

	for (i = 0; i < 8; ++i) {
		/* ���ʱ���½��� */
		DL_GPIO_clearPins(GPIOB, Serial_CLK_PIN);
		delay_us(2);
		//����GPIO��ת���쵼�·�Ӧ����ʱ
		ret |= (DL_GPIO_readPins(GPIOB, Serial_DAT_PIN)==0?0:1) << i;

		/* ���ʱ��������,�ô�������������*/
		DL_GPIO_setPins(GPIOB, Serial_CLK_PIN);
	
		/* �ӳ���Ҫ��5us���� */
		delay_us(5);
	}
	
	return ret;
}

int main(void)
{
    USART_Init();//��ӡ���ڳ�ʼ������·���ͨ�Ŵ��ڳ�ʼ��   Print serial port initialization, four-channel motor communication serial port initialization

    //���õ������    Set motor type
    Set_Motor(MOTOR_TYPE);
    send_upload_data(false,false,true);delay_ms(10); //ƽ���ٶȻ��ּ������,��ϸ���Բο���·������Э�� The mileage is calculated by integrating the average speed. For detailed information, please refer to the four-way driver board protocol
		
    /*MPU6050��ʼ�� MPU6050 Initialization*/
  //  MPU6050_Init();
	//printf("MPU6050 Init done\r\n");
    //DMP��ʼ�� DMP Initialization
    if( mpu_dmp_init() )
    {
        printf("dmp error, continue without DMP\r\n");
    }
    else
    {
        printf("dmp init ok\r\n");
    }

    //��������ʼ��  Buzzer initialization
    // Gyro bias calibration (car must be stationary)
    Calibrate_Gyro_Bias(200);
    printf("Gyro bias calib done\r\n");

    PWM_Buzzer_Init();
    //����״̬����ʼ��  Problem state machine initialization
    //State_Machine_init();
    
    //�����ʱ���жϱ�־ Clear timer interrupt flag
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    //ʹ�ܶ�ʱ���ж�   Enable Timer Interrupt
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    //��ʱ����ʼ��ʱ   Timer start
    DL_TimerA_startCounter(TIMER_0_INST);
    
    //��ʼ���ɹ���LED�ƿ������£���������������   After the initialization is successful, the LED light flashes twice, and the buzzer rings twice
    int i = 0;
    for(i=0;i<4;i++)
    {
        LED2_Toggle();
        Buzzer_Toggle();
        delay_ms(100);
    }

    OLED_Init();  // OLED初始化

	while(1)
	{
        Scheduler_Run();//��ʼ�������������    Start running the task scheduler
					Digtal=IRI2C_ReadAllChannels();  // I2C红外光电模块读取8路数据
					// bit0-bit7顺序反转: 硬件bit7=传感器1(最左), bit0=传感器8(最右)
					Digtal = ((Digtal >> 7) & 0x01) | ((Digtal >> 5) & 0x02) | ((Digtal >> 3) & 0x04) | ((Digtal >> 1) & 0x08) |
					         ((Digtal << 1) & 0x10) | ((Digtal << 3) & 0x20) | ((Digtal << 5) & 0x40) | ((Digtal << 7) & 0x80);
				//printf("Digtal=0x%02X\r\n", Digtal);  // 调试: 查看红外模块原始数据

if(g_LinePortal_flag)
       {    
           switch(State_Machine.Main_State)
			{
				case STOP_STATE:
					Contrl_Pwm(0,0,0,0);
					break;
				
				case QUESTION_1://����1 Question 1
					Question_Task_1();
					break;
				
				case QUESTION_2://����2 Question 2
					Question_Task_2();
					break;
				
				case QUESTION_3://����3 Question 3
					Question_Task_3();				
					break;
				
				case QUESTION_4://����4 Question 4
				  Question_Task_4();	
				break;
					
				default:
					break;
			}	
			
       }
			// 协议解析已移至 UART_0_INST_IRQHandler 中断服务函数中处理
			// Protocol parsing moved to ISR
	}

}
