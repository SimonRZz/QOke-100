#pragma once
// Front panel: OLED 128x64 (SSD1306 or SH1106, I2C 0x3C/0x3D on GPIO 7/8) and a rotary encoder with button
// (A GPIO0, B GPIO1, button GPIO32, contacts to ground). Off until "ui on" (stored): the pins stay untouched.
#include "ui_logic.h"
void ui_start(void (*state)(ui_state *out), ui_cmd cmd);    // at boot, after board_init
bool ui_command(char **args, int n, void (*say)(const char *));   // console command "ui"; false: bad argument
