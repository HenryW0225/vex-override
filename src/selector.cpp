#include "main.h"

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

  int selectedAutonButton = 2;
  if (autonType == LEFT_CLOSE_2PIN) {
    selectedAutonButton = 9;
  } else if (autonType == LEFT_3PIN) {
    selectedAutonButton = 10;
  } else if (autonType == RIGHT_CLOSE_2PIN) {
    selectedAutonButton = 11;
  } else if (autonType == RIGHT_3PIN) {
    selectedAutonButton = 12;
  } else if (autonType == RIGHT_FAR_2PIN) {
    selectedAutonButton = 3;
  } else if (autonType == LEFT_ELIMS) {
    selectedAutonButton = 4;
  } else if (autonType == RIGHT_ELIMS) {
    selectedAutonButton = 5;
  } else if (autonType == SKILLS) {
    selectedAutonButton = 6;
  } else if (autonType == DRIVE_TEST) {
    selectedAutonButton = 7;
  }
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

  if (code == LV_EVENT_CLICKED) {
    int index = lv_obj_get_index(obj);

    switch (index) {
    case 0:
      color = RED;
      break;
    case 1:
      color = BLUE;
      break;
    case 2:
      autonType = LEFT_FAR_2PIN;
      break;
    case 3:
      autonType = RIGHT_FAR_2PIN;
      break;
    case 4:
      autonType = LEFT_ELIMS;
      break;
    case 5:
      autonType = RIGHT_ELIMS;
      break;
    case 6:
      autonType = SKILLS;
      break;
    case 7:
      autonType = DRIVE_TEST;
      break;
    case 8:
      scoringMech.toggleClawPiston();
      break;
    case 9:
      autonType = LEFT_CLOSE_2PIN;
      break;
    case 10:
      autonType = LEFT_3PIN;
      break;
    case 11:
      autonType = RIGHT_CLOSE_2PIN;
      break;
    case 12:
      autonType = RIGHT_3PIN;
      break;
    }

    refresh_all_buttons();
  }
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

void lvgl_screen_init() {
  // leaking memory rn
  create_button("Red", 120, 30, 5, 5);
  create_button("Blue", 120, 30, 135, 5);

  create_button("Left Far 2pin", 120, 40, 5, 50);
  create_button("Right Far 2pin", 120, 40, 135, 50);

  create_button("Left Elims", 120, 40, 5, 95);
  create_button("Right Elims", 120, 40, 135, 95);

  create_button("Skills", 120, 40, 5, 140);
  create_button("Drive Test", 120, 40, 135, 140);

  create_button("Claw Pneumatic", 250, 40, 5, 185);
  create_button("Left Close 2pin", 120, 40, 265, 50);
  create_button("Left 3pin", 120, 40, 265, 95);
  create_button("Right Close 2pin", 120, 40, 265, 140);
  create_button("Right 3pin", 120, 40, 265, 185);

  refresh_all_buttons();
}
