#ifndef TRAFFIC_TEST_UI_H
#define TRAFFIC_TEST_UI_H

#include "app.h"

void ui_draw(const app_state_t *state);
void ui_test_reset(void);
uint32_t ui_test_draw_count(void);

#endif
