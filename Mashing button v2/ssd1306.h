#pragma once
#include <stdint.h>

void ssd1306_init(int sda, int scl);
void ssd1306_clear(void);
void ssd1306_display(void);
void ssd1306_draw_char(int x, int y, char c, int size);
void ssd1306_draw_str(int x, int y, const char *s, int size);
void ssd1306_hline(int x, int y, int w);