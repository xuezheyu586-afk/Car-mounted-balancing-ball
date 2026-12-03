#include "Filter.h"
#include "bsp_mpu6050.h"
#include "delay.h"
/**************************************************************************
Function: Simple Kalman filter
Input   : acceleration��angular velocity
Output  : none
�������ܣ���ȡx��Ƕȼ��׿������˲�
��ڲ��������ٶȻ�ȡ�ĽǶȡ����ٶ�
����  ֵ��x����ٶ�
**************************************************************************/
float dt=0.060;		  //ÿ15ms����һ���˲�                
float Kalman_Filter_x(float Accel,float Gyro)		
{
	static float angle_dot;
	static float angle;
	float Q_angle=0.001; // ����������Э����
	float Q_gyro=0.003;	//0.003 ����������Э���� ����������Э����Ϊһ��һ�����о���
	float R_angle=0.5;		// ����������Э���� �Ȳ���ƫ��
	char  C_0 = 1;
	static float Q_bias, Angle_err;
	static float PCt_0, PCt_1, E;
	static float K_0, K_1, t_0, t_1;
	static float Pdot[4] ={0,0,0,0};
	static float PP[2][2] = { { 1, 0 },{ 0, 1 } };
	angle+=(Gyro - Q_bias) * dt; //�������
	Pdot[0]=Q_angle - PP[0][1] - PP[1][0]; // Pk-����������Э�����΢��

	Pdot[1]=-PP[1][1];
	Pdot[2]=-PP[1][1];
	Pdot[3]=Q_gyro;
	PP[0][0] += Pdot[0] * dt;   // Pk-����������Э����΢�ֵĻ���
	PP[0][1] += Pdot[1] * dt;   // =����������Э����
	PP[1][0] += Pdot[2] * dt;
	PP[1][1] += Pdot[3] * dt;
		
	Angle_err = Accel - angle;	//zk-�������
	
	PCt_0 = C_0 * PP[0][0];
	PCt_1 = C_0 * PP[1][0];
	
	E = R_angle + C_0 * PCt_0;
	
	K_0 = PCt_0 / E;
	K_1 = PCt_1 / E;
	
	t_0 = PCt_0;
	t_1 = C_0 * PP[0][1];

	PP[0][0] -= K_0 * t_0;		 //����������Э����
	PP[0][1] -= K_0 * t_1;
	PP[1][0] -= K_1 * t_0;
	PP[1][1] -= K_1 * t_1;
		
	angle	+= K_0 * Angle_err;	 //�������
	Q_bias	+= K_1 * Angle_err;	 //�������
	angle_dot   = Gyro - Q_bias;	 //���ֵ(�������)��΢��=���ٶ�
	return angle;
}
/**************************************************************************
Function: First order complementary filtering
Input   : acceleration��angular velocity
Output  : none
�������ܣ�һ�׻����˲�
��ڲ��������ٶȻ�ȡ�ĽǶȡ����ٶ�
����  ֵ��x����ٶ�
**************************************************************************/
float Complementary_Filter_x(float angle_m, float gyro_m)
{
	 static float angle;
	 float K1 =0.02; 
   angle = K1 * angle_m+ (1-K1) * (angle + gyro_m * dt);
	 return angle;
}
/**************************************************************************
Function: Simple Kalman filter
Input   : acceleration��angular velocity
Output  : none
�������ܣ���ȡy��Ƕȼ��׿������˲�
��ڲ��������ٶȻ�ȡ�ĽǶȡ����ٶ�
����  ֵ��y����ٶ�
**************************************************************************/
float Kalman_Filter_y(float Accel,float Gyro)		
{
	static float angle_dot;
	static float angle;
	float Q_angle=0.001; // ����������Э����
	float Q_gyro=0.003;	//0.003 ����������Э���� ����������Э����Ϊһ��һ�����о���
	float R_angle=0.5;		// ����������Э���� �Ȳ���ƫ��
	char  C_0 = 1;
	static float Q_bias, Angle_err;
	static float PCt_0, PCt_1, E;
	static float K_0, K_1, t_0, t_1;
	static float Pdot[4] ={0,0,0,0};
	static float PP[2][2] = { { 1, 0 },{ 0, 1 } };
	angle+=(Gyro - Q_bias) * dt; //�������
	Pdot[0]=Q_angle - PP[0][1] - PP[1][0]; // Pk-����������Э�����΢��
	Pdot[1]=-PP[1][1];
	Pdot[2]=-PP[1][1];
	Pdot[3]=Q_gyro;
	PP[0][0] += Pdot[0] * dt;   // Pk-����������Э����΢�ֵĻ���
	PP[0][1] += Pdot[1] * dt;   // =����������Э����
	PP[1][0] += Pdot[2] * dt;
	PP[1][1] += Pdot[3] * dt;
	Angle_err = Accel - angle;	//zk-�������
	
	PCt_0 = C_0 * PP[0][0];
	PCt_1 = C_0 * PP[1][0];
	
	E = R_angle + C_0 * PCt_0;
	
	K_0 = PCt_0 / E;
	K_1 = PCt_1 / E;
	
	t_0 = PCt_0;
	t_1 = C_0 * PP[0][1];

	PP[0][0] -= K_0 * t_0;		 //����������Э����
	PP[0][1] -= K_0 * t_1;
	PP[1][0] -= K_1 * t_0;
	PP[1][1] -= K_1 * t_1;
		
	angle	+= K_0 * Angle_err;	   //�������
	Q_bias	+= K_1 * Angle_err;	 //�������
	angle_dot   = Gyro - Q_bias;	//���ֵ(�������)��΢��=���ٶ�
	return angle;
}
/**************************************************************************
Function: First order complementary filtering
Input   : acceleration��angular velocity
Output  : none
�������ܣ�һ�׻����˲�
��ڲ��������ٶȻ�ȡ�ĽǶȡ����ٶ�
����  ֵ��y����ٶ�
**************************************************************************/
float Complementary_Filter_y(float angle_m, float gyro_m)
{
	 static float angle;
	 float K1 =0.02;
   angle = K1 * angle_m+ (1-K1) * (angle + gyro_m * dt);
	 return angle;
}

static float gyro_z_bias = 0.0f;  // 陀螺仪Z轴零偏  Gyro Z-axis bias

/**************************************************************************
Function: Calibrate gyro Z-axis bias (call when stationary at startup)
Input   : samples - number of samples to average
Output  : none
**************************************************************************/
void Calibrate_Gyro_Bias(int samples)
{
    float sum = 0.0f;
    for (int i = 0; i < samples; i++) {
        short raw[3];
        MPU6050ReadGyro(raw);
        sum += raw[2] * 2000.0f / 32768.0f;
        delay_ms(5);
    }
    gyro_z_bias = sum / samples;
}

/**************************************************************************
Function: Reset yaw angle to zero
**************************************************************************/
void Reset_Yaw(void)
{
    Yaw_Gyro_Integrate(0.0f);  // won't reset, need direct access
}

/**************************************************************************
Function: Yaw gyro integration
Input   : gyro_z - Z-axis angular velocity (degrees/sec)
Output  : yaw angle (degrees, -180 to 180)
Note    : MPU6050 has no magnetometer, yaw will drift over time
**************************************************************************/
float Yaw_Gyro_Integrate(float gyro_z)
{
    static float yaw_angle = 0;
    yaw_angle += (gyro_z - gyro_z_bias) * 0.01f;  // dt = 10ms = 0.01s, 减去零偏
    while (yaw_angle > 180.0f)  yaw_angle -= 360.0f;
    while (yaw_angle < -180.0f) yaw_angle += 360.0f;
    return yaw_angle;
}