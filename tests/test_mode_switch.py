import re
import unittest
from pathlib import Path
from host_support import compile_run, function

ROOT = Path(__file__).resolve().parents[1]
USER = ROOT / 'firmware/stm32-gimbal/USER'


class ModeSwitchTests(unittest.TestCase):
    def test_button_resets_pid_during_travel_finite_hold_and_forever_hold(self):
        source = (USER / 'MiniBalance.c').read_text(encoding='utf-8')
        defines = '\n'.join(re.findall(r'^#define\s+[^\n]+', source, re.M))
        call = re.search(r'^\s*(Mode1_Loop\([^;]*\);)', source, re.M).group(1)
        for hold, press_at in [(0, 1), (100, 2), (-1, 2)]:
            with self.subTest(hold=hold):
                compile_run('''
#include <assert.h>
#include <stdio.h>
#include "Pid.h"
typedef unsigned char u8;
''' + defines + '''
int m1_seq_target[M1_SEQ_LEN];
int m1_seq_hold[M1_SEQ_LEN];
int m1_seq_speed[M1_SEQ_LEN];
u8 current_mode = MODE_1, pid_in_deadzone;
float pid_out, g_pid_kp = 0.05f, g_pid_ki = 0.01f, g_pid_kd = 3.0f;
int Motor2_T_Position, Motor2_Current_Position;
u8 motor2_ID = 2, motor2_Position_data_task[9];
static int scans, press_at, speed;
void Send_Speed(int value) { speed = value; }
void Send_Position(u8 id, u8 *frame, int pos) { (void)id; (void)frame; (void)pos; }
void Query_Feedback(void) { Motor2_Current_Position = Motor2_T_Position; }
void delay_ms(int ms) { (void)ms; }
u8 Button_Scan(void) { return ++scans == press_at; }
static int my_abs(int value) { return value < 0 ? -value : value; }
''' + function(USER / 'MiniBalance.c', 'Switch_Mode') + '\n' +
                            function(USER / 'MiniBalance.c', 'Mode1_Loop') + '''
int main(void) {
    PidTypeDef pid_y;
    float gains[3] = {1, 1, 1};
    int i;
    PID_Init(&pid_y, PID_POSITION, gains, 20, 4);
    pid_y.Iout = 3;
    pid_y.error[0] = 2;
    for (i = 0; i < M1_SEQ_LEN; ++i) {
        m1_seq_target[i] = 100;
        m1_seq_hold[i] = HOLD;
        m1_seq_speed[i] = 50;
    }
    press_at = PRESS_AT;
    CALL
    assert(current_mode == MODE_2);
    assert(speed == M2_MOTOR_SPEED);
    assert(Motor2_T_Position == M2_MOTOR_BASE);
    assert(pid_y.Iout == 0 && pid_y.error[0] == 0);
    assert(pid_y.Kp == g_pid_kp && pid_y.Ki == g_pid_ki && pid_y.Kd == g_pid_kd);
    return 0;
}
'''.replace('HOLD', str(hold)).replace('PRESS_AT', str(press_at)).replace('CALL', call),
                            includes=[USER], extra_sources=[USER / 'Pid.c'])


if __name__ == '__main__':
    unittest.main()
