#include "main.h"
#include <cstdio>

std::vector<lvgl_button> button_map;

void refresh_all_buttons() {
  for (int i = 0; i < button_map.size(); i++) {
    lv_style_set_border_color(button_map.at(i).style, lv_color_white());
    lv_style_set_text_color(button_map.at(i).style, lv_color_white());
  }

  if (color == RED) {
    lv_style_set_border_color(button_map.at(0).style, lv_color_hex(0xFF3131));
    lv_style_set_text_color(button_map.at(0).style, lv_color_hex(0xFF3131));
  } else if (color == BLUE) {
    lv_style_set_border_color(button_map.at(1).style, lv_color_hex(0x00D2FF));
    lv_style_set_text_color(button_map.at(1).style, lv_color_hex(0x00D2FF));
  }

  const int selectedAutonButton = 2 + static_cast<int>(autonType);
  lv_style_set_border_color(button_map.at(selectedAutonButton).style, lv_color_hex(0x39FF14));
  lv_style_set_text_color(button_map.at(selectedAutonButton).style, lv_color_hex(0x39FF14));

  for (int i = 0; i < button_map.size(); i++) {
    if (!lv_obj_has_flag(button_map.at(i).button, LV_OBJ_FLAG_HIDDEN)) {
      lv_obj_add_flag(button_map.at(i).button, LV_OBJ_FLAG_HIDDEN);
      lv_obj_remove_flag(button_map.at(i).button, LV_OBJ_FLAG_HIDDEN);
    }
  }
}

static void event_handler(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *obj = lv_event_get_target_obj(e);

  if (code != LV_EVENT_CLICKED) {
    return;
  }

  const int index = lv_obj_get_index(obj);
  if (index == 0) {
    color = RED;
  } else if (index == 1) {
    color = BLUE;
  } else if (index >= 2 && index < static_cast<int>(button_map.size())) {
    autonType = static_cast<AutonType>(index - 2);
  }

  refresh_all_buttons();
}

void create_button(std::string button_text, int width, int height, int x, int y) {
  lv_style_t *style = new lv_style_t();
  lv_style_init(style);
  lv_style_set_bg_color(style, lv_color_black());
  lv_style_set_border_width(style, 2);
  lv_style_set_border_color(style, lv_color_white());

  lv_obj_t *btn = lv_button_create(lv_screen_active());
  lv_obj_add_event_cb(btn, event_handler, LV_EVENT_ALL, NULL);
  lv_obj_align(btn, LV_ALIGN_TOP_LEFT, x, y);
  lv_obj_set_size(btn, width, height);
  lv_obj_add_style(btn, style, 0);

  lv_obj_t *label = lv_label_create(btn);
  lv_label_set_text(label, button_text.c_str());
  lv_obj_center(label);

  lvgl_button button = {btn, label, style};
  button_map.push_back(button);
}

// runs on LVGL's own task, so the label can be written without locking
static void refresh_pose_label(lv_timer_t *timer) {
  lv_obj_t *label = static_cast<lv_obj_t *>(lv_timer_get_user_data(timer));
  const Pose pose = chassis.getOdometry().getPose();
  char text[96];
  std::snprintf(text, sizeof(text), "X %.2f   Y %.2f   Theta %.2f\nV %.2f   H %.2f", pose.x, pose.y, pose.theta,
                verticalWheel.getDistanceTraveled(), horizontalWheel.getDistanceTraveled());
  lv_label_set_text(label, text);
}

void lvgl_screen_init() {
  // leaking memory rn
  create_button("Red", 110, 32, 5, 5);
  create_button("Blue", 110, 32, 120, 5);

  create_button("Left 3Pin", 110, 40, 5, 45);
  create_button("R 3Pin Elim", 110, 40, 120, 45);
  create_button("Left 4Pin", 110, 40, 235, 45);
  create_button("Right 4Pin", 110, 40, 350, 45);

  create_button("Left SWP", 110, 40, 5, 92);
  create_button("Right SWP", 110, 40, 120, 92);
  create_button("Skills", 110, 40, 235, 92);
  create_button("Drive Test", 110, 40, 350, 92);
  create_button("Motor Test", 110, 32, 350, 5);
  create_button("R 3Pin Qual", 110, 32, 235, 5);

  lv_obj_t *pose_label = lv_label_create(lv_screen_active());
  lv_obj_set_width(pose_label, 470);
  lv_obj_set_style_text_align(pose_label, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_color(pose_label, lv_color_white(), 0);
  lv_obj_set_style_text_font(pose_label, &lv_font_montserrat_24, 0);
  lv_obj_align(pose_label, LV_ALIGN_TOP_MID, 0, 140);
  lv_timer_create(refresh_pose_label, 200, pose_label);

  refresh_all_buttons();
}
