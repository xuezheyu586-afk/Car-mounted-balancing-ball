#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stddef.h>


typedef struct
{
    uint8_t mode;
    // PID ������
    float Kp;
    float Ki;
    float Kd;

    float max_out;  // ������
    float max_iout; // ���������

    float set;
    float fdb;

    float out;
    float Pout;
    float Iout;
    float Dout;
    float Dbuf[3];  // ΢���� 0���� 1��һ�� 2���ϴ�
    float error[3]; // ����� 0���� 1��һ�� 2���ϴ�
} PidTypeDef;

enum PID_MODE
{
    PID_POSITION = 0,
    PID_DELTA
};

#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }

// ��������
void PID_Init(PidTypeDef *pid, uint8_t mode, const float PID[3], float max_out, float max_iout);
float PID_Calc(PidTypeDef *pid, float ref, float set);
void PID_clear(PidTypeDef *pid);
void pid_reset(PidTypeDef *pid, float p, float i, float d);

#endif // PID_H
