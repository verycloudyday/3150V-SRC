#ifndef SCREEN_GUI_H
#define SCREEN_GUI_H

#define AUTO_COUNT 4

// 0 = nothing picked, 1 = top auto ... 4 = bottom auto (TEST / CALIBRATE don't change it)
extern int AutoSelectorVal;
extern const char *AutoNames[AUTO_COUNT];

// Draws the whole selector screen
extern void DisplayAutoSelector();
// Call every loop: handles taps (TEST, CALIBRATE, autos, CONFIRM) and refreshes the live values.
// Returns true once CONFIRM has been pressed.
extern bool AutoSelectorUpdate();
// Screen shown once an auto has been confirmed
extern void DisplayAutoConfirmed();
#endif
