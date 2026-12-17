//
// Created by RM UI Designer
// Static Edition
//

#ifndef UI_g_H
#define UI_g_H

#include "ui_interface.h"

extern ui_interface_line_t *ui_g_Ungroup_line1;
extern ui_interface_line_t *ui_g_Ungroup_line2;
extern ui_interface_line_t *ui_g_Ungroup_line3;
extern ui_interface_line_t *ui_g_Ungroup_line4;
extern ui_interface_line_t *ui_g_Ungroup_line5;

void ui_init_g_Ungroup(void);
void ui_update_g_Ungroup(void);
void ui_remove_g_Ungroup(void);

extern ui_interface_rect_t *ui_g_dynamic1_spin_state;
extern ui_interface_rect_t *ui_g_dynamic1_aiming_state;
extern ui_interface_rect_t *ui_g_dynamic1_shooting_state;
extern ui_interface_rect_t *ui_g_dynamic1_lock_state;
extern ui_interface_rect_t *ui_g_dynamic1_friction_state;

void ui_init_g_dynamic1(void);
void ui_update_g_dynamic1(void);
void ui_remove_g_dynamic1(void);

extern ui_interface_number_t *ui_g_dynamic2_yaw_float;
extern ui_interface_number_t *ui_g_dynamic2_pitch_float;
extern ui_interface_number_t *ui_g_dynamic2_roll_float;
extern ui_interface_number_t *ui_g_dynamic2_supercap_float;
extern ui_interface_line_t *ui_g_dynamic2_scapline;

void ui_init_g_dynamic2(void);
void ui_update_g_dynamic2(void);
void ui_remove_g_dynamic2(void);

extern ui_interface_string_t *ui_g_text1_yaw;
extern ui_interface_string_t *ui_g_text1_pitch;
extern ui_interface_string_t *ui_g_text1_roll;
extern ui_interface_string_t *ui_g_text1_cap;
extern ui_interface_rect_t *ui_g_text1_scap;

void ui_init_g_text1(void);
void ui_update_g_text1(void);
void ui_remove_g_text1(void);

extern ui_interface_string_t *ui_g_text2_lock;
extern ui_interface_string_t *ui_g_text2_fiction;
extern ui_interface_string_t *ui_g_text2_spin;
extern ui_interface_string_t *ui_g_text2_aimi;
extern ui_interface_string_t *ui_g_text2_shoot;

void ui_init_g_text2(void);
void ui_update_g_text2(void);
void ui_remove_g_text2(void);


#endif // UI_g_H
