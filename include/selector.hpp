#pragma once

#include "liblvgl/lvgl.h"
#include <vector>

void lvgl_screen_init();
void refresh_all_buttons();

typedef struct {
  lv_obj_t *button;
  lv_obj_t *label;
  lv_style_t *style;
} lvgl_button;

extern std::vector<lvgl_button> button_map;
