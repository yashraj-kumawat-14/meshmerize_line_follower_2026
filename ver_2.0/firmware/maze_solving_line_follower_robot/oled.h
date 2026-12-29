#ifndef OLED_H
#define OLED_H
#include <stdbool.h>
void oled_init(void);
void oled_clear(void);
void oled_pixel(int x, int y, bool on);
void oled_line(int x0, int y0, int x1, int y1);
void oled_box(int x, int y, int w, int h);
void oled_text(int x, int y, const char *s);
void oled_printf(int row, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void oled_show(void);
#endif
