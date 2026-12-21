/* Full-screen Wi-Fi manager (status, network list, German QWERTZ keyboard). Driven by the GUI task. */
#pragma once
#include <stdbool.h>
void wifiui_open(void);
bool wifiui_active(void);
void wifiui_tap(int x, int y);      /* finger lifted at x,y */
void wifiui_poll(void);             /* call regularly: redraws the status page when the connection changed */
