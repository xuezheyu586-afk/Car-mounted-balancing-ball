#include "app_irtracking.h"

// 位置式PID参数 (与ALL_TEST2�致的增量式架�)
const float IRTrack_Trun_KP = 50.0f;     // Kp: 比例系数 (进一步降低，减少过冲)
const float IRTrack_Trun_KI = 0.0f;     // Ki: 积分系数 (直道稳定优先，关闭积分)
const float IRTrack_Trun_KD = 6.0f;     // Kd: 微分系数 (适度阻尼抑制振荡)
#define IRR_SPEED 			  350  //巡线速度   Patrol speed
#define CHANGE_THRESHOLD 3
#define IRR_DZ_ENTER         40   //进入输出死区阈值(低于此值进入死区)
#define IRR_DZ_EXIT          70   //退出输出死区阈值(高于此值退出死区,迟滞防抖)
#define KP_SMALL             10.0f //小偏差时轻柔Kp (直道轻轻回中)
#define KP_NORMAL            60.0f //正常Kp (弯道全力转弯)
#define KP_THRESHOLD         2.0f  //偏差阈值: |err|<2用小Kp, |err|>=2用正常Kp
#define WEIGHT_BIAS          25    //负重补偿: 正值=左转补偿(右轮重), 负值=右转补偿(左轮重)
const float pid_out_max = 300.0f;       // PID输出限幅 (增量�,匹配V_z量程)
const float Integral_max = 200.0f;      // �分限幅�
int pid_output_IRR = 0;
u8 trun_flag = 0;
static int8_t err = 0;
// �洢��һ�εĴ������������
static uint8_t prev_sensor_data = 0;
extern uint8_t Digtal;

float PID_IR_Calc(float actual_value, int reset)
{
    // 位置式 PID 计算 (带死区积分清零)
    // out = Kp*e + Ki*Σe + Kd*Δe
    float error;
    static float Integral = 0;
    static float prev_error = 0;
    float derivative;
    float pid_out;
    if (reset) {
        Integral = 0;      // 死区内清积分
        prev_error = 0;    // 死区内清微分历史
    }

    error = actual_value;  // 质心偏差, >0=右偏, <0=左偏

    // 积分累加 + 限幅
    Integral += error;
    if (Integral > Integral_max) Integral = Integral_max;
    if (Integral < -Integral_max) Integral = -Integral_max;

    // 微分 = 误差变化量 (Δe)
    derivative = error - prev_error;

    // ---------- 位置式 PID 核心公式 ----------
    // P项: Kp * 当前偏差     — 基础转向力
    // I项: Ki * 累计积分     — 消除稳态偏差
    // D项: Kd * 误差变化率   — 阻尼, 抑制过冲和振荡
    pid_out = IRTrack_Trun_KP * error
            + IRTrack_Trun_KI * Integral
            + IRTrack_Trun_KD * derivative;

    prev_error = error;  // 保存本次误差供下次微分使用

    // 输出限幅
    if (pid_out > pid_out_max)  pid_out = pid_out_max;
    if (pid_out < -pid_out_max) pid_out = -pid_out_max;

    return pid_out;
}

void IRI2C_WriteByte(uint8_t addr, uint8_t dat) {
    uint8_t temp[2];
    temp[0] = addr;
    temp[1] = dat;
 
    DL_I2C_fillControllerTXFIFO(Sensor_INST, temp, 2);
    while (!(DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
 
    DL_I2C_startControllerTransfer(Sensor_INST, IR_I2C_ADDR, DL_I2C_CONTROLLER_DIRECTION_TX, 2);
    while (DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS);
    while (!(DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_flushControllerTXFIFO(Sensor_INST);
}
 
uint8_t IRI2C_ReadByte(uint8_t addr) {
    uint8_t data;
 
    DL_I2C_fillControllerTXFIFO(Sensor_INST, &addr, 1);
	
	DL_I2C_disableInterrupt(Sensor_INST, DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
	
    while (!(DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_startControllerTransfer(Sensor_INST, IR_I2C_ADDR, DL_I2C_CONTROLLER_DIRECTION_TX, 1);
    while (DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS);
    while (!(DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
//    DL_I2C_flushControllerTXFIFO(Sensor_INST);
 
    DL_I2C_startControllerTransfer(Sensor_INST, IR_I2C_ADDR, DL_I2C_CONTROLLER_DIRECTION_RX, 1);
    while (DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS);
    while (!(DL_I2C_getControllerStatus(Sensor_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    data = DL_I2C_receiveControllerData(Sensor_INST);
 
    return data;
}



// 读取8路红外光电模块全部通道 (I2C寄存器0x30)
// bit0=传感器1(最左), bit7=传感器8(最右), 0=黑线, 1=白线
uint8_t IRI2C_ReadAllChannels(void)
{
    return IRI2C_ReadByte(0x30);
}

void deal_IRdata(u8 *x1,u8 *x2,u8 *x3,u8 *x4,u8 *x5,u8 *x6,u8 *x7,u8 *x8)
{
	u8 IRbuf = 0xFF;
	IRbuf = IRI2C_ReadByte(0x30);

	*x1 = (IRbuf>>0)&0x01;  // bit0 = 传感器1
	*x2 = (IRbuf>>1)&0x01;  // bit1 = 传感器2
	*x3 = (IRbuf>>2)&0x01;  // bit2 = 传感器3
	*x4 = (IRbuf>>3)&0x01;  // bit3 = 传感器4
	*x5 = (IRbuf>>4)&0x01;  // bit4 = 传感器5
	*x6 = (IRbuf>>5)&0x01;  // bit5 = 传感器6
	*x7 = (IRbuf>>6)&0x01;  // bit6 = 传感器7
	*x8 = (IRbuf>>7)&0x01;  // bit7 = 传感器8
}


void printf_i2c_data(void)
{
    static uint8_t ir_x1,ir_x2,ir_x3,ir_x4,ir_x5,ir_x6,ir_x7,ir_x8;
    deal_IRdata(&ir_x1,&ir_x2,&ir_x3,&ir_x4,&ir_x5,&ir_x6,&ir_x7,&ir_x8);
    printf("x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d\r\n",ir_x1,ir_x2,ir_x3,ir_x4,ir_x5,ir_x6,ir_x7,ir_x8);
}
void LineWalking(void)
{
    LineWalking_Speed(IRR_SPEED);
}

void LineWalking_Speed(int16_t speed)
{
    // 8路加权质心法: 计算连续err偏差, 与ALL_TEST2思路一致
    // 8路权重: -7,-5,-3,-1,1,3,5,7 (对称)
    static float err_continuous = 0.0f;
    const short weights[8] = {-7, -5, -3, -1, 1, 3, 5, 7};
    u8 sensors[8];
    float weighted_sum = 0;
    int black_count = 0;

    // 读取8路传感器数据
    sensors[0] = (Digtal >> 0) & 0x01;
    sensors[1] = (Digtal >> 1) & 0x01;
    sensors[2] = (Digtal >> 2) & 0x01;
    sensors[3] = (Digtal >> 3) & 0x01;
    sensors[4] = (Digtal >> 4) & 0x01;
    sensors[5] = (Digtal >> 5) & 0x01;
    sensors[6] = (Digtal >> 6) & 0x01;
    sensors[7] = (Digtal >> 7) & 0x01;

    // 加权求和: 只统计检测到黑线(0)的传感器
    for (int i = 0; i < 8; i++)
    {
        if (sensors[i] == 0)       // 0 = 检测到黑线
        {
            weighted_sum += weights[i];
            black_count++;
        }
    }

    // 加权质心法: 归一化得到连续偏差值
    if (black_count > 0)
    {
        err_continuous = weighted_sum / black_count;  // 连续值 ~ ±7
    }
    // 全白(丢线): err_continuous 保持上次有效值

    // ========== 两档Kp控制: 小偏轻柔回中, 弯道全力转弯 ==========
    if (err_continuous < KP_THRESHOLD && err_continuous > -KP_THRESHOLD)
    {
        // 直道小偏: 只用轻柔Kp, 无积分无微分, 轻轻推回中心
        pid_output_IRR = (int)(KP_SMALL * err_continuous);
    }
    else
    {
        // 弯道大偏: 正常PID全力转弯
        pid_output_IRR = (int)(PID_IR_Calc(err_continuous, 0));
    }

    // ========== 输出死区 (滞环): 防电机微抖 ==========
    static int in_dz = 0;
    if (in_dz)
    {
        if (pid_output_IRR > IRR_DZ_EXIT || pid_output_IRR < -IRR_DZ_EXIT)
            in_dz = 0;
        else
            pid_output_IRR = 0;
    }
    else
    {
        if (pid_output_IRR < IRR_DZ_ENTER && pid_output_IRR > -IRR_DZ_ENTER)
        {
            in_dz = 1;
            pid_output_IRR = 0;
        }
    }

    Motion_Car_Control(speed, 0, pid_output_IRR + WEIGHT_BIAS);
}



//�������λ�ں��߻����ڰ�����	Detection is now on the black line or on the white line
int LineCheck(void)
{
    static u8 x1,x2,x3,x4,x5,x6,x7,x8;

    // �滻ԭ�� deal_IRdata��ֱ�Ӵ�Digtal���
    x1 = (Digtal >> 0) & 0x01;
    x2 = (Digtal >> 1) & 0x01;
    x3 = (Digtal >> 2) & 0x01;
    x4 = (Digtal >> 3) & 0x01;
    x5 = (Digtal >> 4) & 0x01;
    x6 = (Digtal >> 5) & 0x01;
    x7 = (Digtal >> 6) & 0x01;
    x8 = (Digtal >> 7) & 0x01;

    // ȫ��������=1 �� ȫ�׵ף�û�к���
    if(x1 && x2 && x3 && x4 && x5 && x6 && x7 && x8)
    {
        return WHITE;
    }
    else
    {
        return BLACK;
    }
}



