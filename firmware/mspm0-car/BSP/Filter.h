#ifndef __FILTER_H
#define __FILTER_H
float Kalman_Filter_x(float Accel,float Gyro);
float Complementary_Filter_x(float angle_m, float gyro_m);
float Kalman_Filter_y(float Accel,float Gyro);
float Complementary_Filter_y(float angle_m, float gyro_m);
float Yaw_Gyro_Integrate(float gyro_z);
void Calibrate_Gyro_Bias(int samples);
void Reset_Yaw(void);

#endif
