#include "usart.h"
#include "questions.h"

extern volatile int g_LinePortal_flag;

#define RE_0_BUFF_LEN_MAX	128

volatile uint8_t  recv0_buff[RE_0_BUFF_LEN_MAX] = {0};
volatile uint16_t recv0_length = 0;
volatile uint8_t  recv0_flag = 0;

void USART_Init(void)
{
	// SYSCFG初始化
	// SYSCFG initialization
	SYSCFG_DL_init();
	//清除串口中断标志
	//Clear the serial port interrupt flag
	NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(Motor_INST_INT_IRQN);
	//使能串口中断
	//Enable serial port interrupt
	NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(Motor_INST_INT_IRQN);

}

//串口发送一个字节
//The serial port sends a byte
void USART_SendData(unsigned char data)
{
	//当串口0忙的时候等待
	//Wait when serial port 0 is busy
	while( DL_UART_isBusy(UART_0_INST) == true );
	//发送
	//send
	DL_UART_Main_transmitData(UART_0_INST, data);
}


#if !defined(__MICROLIB)
//不使用微库的话就需要添加下面的函数
//If you don't use the micro library, you need to add the following function
#if (__ARMCLIB_VERSION <= 6000000)
//如果编译器是AC5  就定义下面这个结构体
//If the compiler is AC5, define the following structure
struct __FILE
{
	int handle;
};
#endif

FILE __stdout;

//定义_sys_exit()以避免使用半主机模式
//Define _sys_exit() to avoid using semihosting mode
void _sys_exit(int x)
{
	x = x;
}
#endif


//printf函数重定义
//printf function redefinition
int fputc(int ch, FILE *stream)
{
	//当串口0忙的时候等待，不忙的时候再发送传进来的字符
	//Wait when serial port 0 is busy, and send the incoming characters when it is not busy
	while( DL_UART_isBusy(UART_0_INST) == true );
	
	DL_UART_Main_transmitData(UART_0_INST, ch);
	
	return ch;
}

//串口的中断服务函数
//Serial port interrupt service function
void UART_0_INST_IRQHandler(void)
{
	uint16_t receivedData = 0;
	
	//如果产生了串口中断
	//If a serial port interrupt occurs
	switch( DL_UART_getPendingInterrupt(UART_0_INST) )
	{
		case DL_UART_IIDX_RX://如果是接收中断	If it is a receive interrupt
		{
			// 接收发送过来的数据并回显	Receive the data and echo it back
			receivedData = DL_UART_Main_receiveData(UART_0_INST);
			USART_SendData((unsigned char)receivedData);

			// 协议解析 —— 处理 "$1#" 等指令
			UART_Protocol_Parse((uint8_t)receivedData);
		}
			// 检查缓冲区是否已满	Check if the buffer is full
			if (recv0_length < RE_0_BUFF_LEN_MAX - 1)
			{
				recv0_buff[recv0_length++] = receivedData;
			}
			else
			{
				recv0_length = 0;
			}

			// 标记接收标志	Mark receiving flag
			recv0_flag = 1;

			break;
		
		default://其他的串口中断	Other serial port interrupts
			break;
	}
}

void uart0_send_string(char* str)
{
	while(str!=0&&*str!=0)
	{
		USART_SendData(*str++);
	}
}


/**
   * @brief  上位机串口协议解析 —— 包头'$' + ID + 包尾'#'
   *         例: "$1#" 执行 Question_Task_1()
   *             "$2#" 执行 Question_Task_2()
   *             "$3#" 执行 Question_Task_3()
   *             "$4#" 执行 Question_Task_4()
   * @param  data: 从串口接收到的单个字节
   */
  void UART_Protocol_Parse(uint8_t data)
  {
      static uint8_t  rx_buf[8];      /* ID缓冲区，支持多位数 */
      static uint8_t  rx_idx = 0;     /* 缓冲区写入位置 */
      static uint8_t  rx_start = 0;   /* 帧头标志: 1=已收到'$' */

      /* 包头 —— 开始新一帧 */
      if (data == '$') {
          rx_start = 1;
          rx_idx  = 0;
          return;
      }

      /* 未收到包头，丢弃 */
      if (rx_start == 0) {
          return;
      }

      /* 包尾 —— 解析ID并执行 */
      if (data == '#') {
          rx_buf[rx_idx] = '\0';
          rx_start = 0;

          /* 字符串转数字 */
          uint8_t id = 0;
          for (uint8_t i = 0; i < rx_idx; i++) {
              if (rx_buf[i] >= '0' && rx_buf[i] <= '9') {
                  id = id * 10 + (rx_buf[i] - '0');
              }
          }

          /* ID 分发 */
          switch (id) {
              case 1:
                  State_Machine.Main_State = QUESTION_1;
                  g_LinePortal_flag = 1;
                  break;
              case 2:
                  State_Machine.Main_State = QUESTION_2;
                  g_LinePortal_flag = 1;
                  break;
              case 3:
                  State_Machine.Main_State = QUESTION_3;
                  g_LinePortal_flag = 1;
                  break;
              case 4:
                  State_Machine.Main_State = QUESTION_4;
                  g_LinePortal_flag = 1;
                  break;
              default: break;              /* 未知ID，忽略 */
          }
          return;
      }

      /* 中间数据（ID本身），防溢出 */
      if (rx_idx < sizeof(rx_buf) - 1) {
          rx_buf[rx_idx++] = data;
      }
  }
