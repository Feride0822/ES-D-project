#include "ui.h"

static uint32_t draw_count;

void ui_draw(const app_state_t *state)
{
    (void)state;
    draw_count++;
}

void ui_test_reset(void)
{
    draw_count = 0u;
}

uint32_t ui_test_draw_count(void)
{
    return draw_count;
}
