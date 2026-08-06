#ifndef DISPLAY_EMULATOR_H
#define DISPLAY_EMULATOR_H

#include <stdbool.h>

bool init_display(void);
void update_display(const bool* chip8_display);
bool process_events(bool* keypad);
void cleanup_display(void);

#endif