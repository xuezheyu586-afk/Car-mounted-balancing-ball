import unittest
from pathlib import Path
from host_support import compile_run, function

ROOT = Path(__file__).resolve().parents[1]
UART_PATHS = ['firmware/mspm0-car/BSP/usart.c']


class UartStringTests(unittest.TestCase):
    def test_null_empty_and_normal_string(self):
        for path in UART_PATHS:
            for argument, expected in [("NULL", ""), ('""', ""), ('"hello"', "hello")]:
                with self.subTest(source=path, argument=argument):
                    compile_run("""
#include <assert.h>
#include <stddef.h>
#include <string.h>
static char output[32];
static unsigned used;
void USART_SendData(char ch) { output[used++] = ch; }
""" + function(ROOT / path, "uart0_send_string") + """
int main(void) {
    uart0_send_string(ARGUMENT);
    assert(strcmp(output, "EXPECTED") == 0);
    return 0;
}
""".replace("ARGUMENT", argument).replace("EXPECTED", expected))


if __name__ == "__main__":
    unittest.main()
