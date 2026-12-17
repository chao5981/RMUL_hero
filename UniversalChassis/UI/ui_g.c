//
// Created by RM UI Designer
// Static Edition
//

#include <string.h>

#include "ui_interface.h"

ui_5_frame_t ui_g_Ungroup_0;

ui_interface_line_t *ui_g_Ungroup_line1 = (ui_interface_line_t*)&(ui_g_Ungroup_0.data[0]);
ui_interface_line_t *ui_g_Ungroup_line2 = (ui_interface_line_t*)&(ui_g_Ungroup_0.data[1]);
ui_interface_line_t *ui_g_Ungroup_line3 = (ui_interface_line_t*)&(ui_g_Ungroup_0.data[2]);
ui_interface_line_t *ui_g_Ungroup_line4 = (ui_interface_line_t*)&(ui_g_Ungroup_0.data[3]);
ui_interface_line_t *ui_g_Ungroup_line5 = (ui_interface_line_t*)&(ui_g_Ungroup_0.data[4]);

int line1_y = 387;
int line2_y = 539;
int line3_y = 387;
int line4_y = 353;
int line5_y = 353;
int line2_x = 960;

void _ui_init_g_Ungroup_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Ungroup_0.data[i].figure_name[0] = 0;
        ui_g_Ungroup_0.data[i].figure_name[1] = 0;
        ui_g_Ungroup_0.data[i].figure_name[2] = i + 0;
        ui_g_Ungroup_0.data[i].operate_type = 1;
    }
    for (int i = 5; i < 5; i++) {
        ui_g_Ungroup_0.data[i].operate_type = 0;
    }

    ui_g_Ungroup_line1->figure_type = 0;
    ui_g_Ungroup_line1->operate_type = 1;
    ui_g_Ungroup_line1->layer = 0;
    ui_g_Ungroup_line1->color = 0;
    ui_g_Ungroup_line1->start_x = 826;
    ui_g_Ungroup_line1->start_y = line1_y;
    ui_g_Ungroup_line1->width = 3;
    ui_g_Ungroup_line1->end_x = 1097;
    ui_g_Ungroup_line1->end_y = line1_y;

    ui_g_Ungroup_line2->figure_type = 0;
    ui_g_Ungroup_line2->operate_type = 1;
    ui_g_Ungroup_line2->layer = 0;
    ui_g_Ungroup_line2->color = 0;
    ui_g_Ungroup_line2->start_x = line2_x;
    ui_g_Ungroup_line2->start_y = line2_y;
    ui_g_Ungroup_line2->width = 3;
    ui_g_Ungroup_line2->end_x = line2_x;
    ui_g_Ungroup_line2->end_y = line5_y;

    ui_g_Ungroup_line3->figure_type = 0;
    ui_g_Ungroup_line3->operate_type = 1;
    ui_g_Ungroup_line3->layer = 0;
    ui_g_Ungroup_line3->color = 0;
    ui_g_Ungroup_line3->start_x = 860;
    ui_g_Ungroup_line3->start_y = line3_y;
    ui_g_Ungroup_line3->width = 3;
    ui_g_Ungroup_line3->end_x = 1060;
    ui_g_Ungroup_line3->end_y = line3_y;

    ui_g_Ungroup_line4->figure_type = 0;
    ui_g_Ungroup_line4->operate_type = 1;
    ui_g_Ungroup_line4->layer = 0;
    ui_g_Ungroup_line4->color = 0;
    ui_g_Ungroup_line4->start_x = 888;
    ui_g_Ungroup_line4->start_y = line4_y;
    ui_g_Ungroup_line4->width = 3;
    ui_g_Ungroup_line4->end_x = 1037;
    ui_g_Ungroup_line4->end_y = line4_y;

    ui_g_Ungroup_line5->figure_type = 0;
    ui_g_Ungroup_line5->operate_type = 1;
    ui_g_Ungroup_line5->layer = 0;
    ui_g_Ungroup_line5->color = 0;
    ui_g_Ungroup_line5->start_x = 884;
    ui_g_Ungroup_line5->start_y = line5_y;
    ui_g_Ungroup_line5->width = 3;
    ui_g_Ungroup_line5->end_x = 1039;
    ui_g_Ungroup_line5->end_y = line5_y;


    ui_proc_5_frame(&ui_g_Ungroup_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Ungroup_0, sizeof(ui_g_Ungroup_0));
}

void _ui_update_g_Ungroup_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Ungroup_0.data[i].operate_type = 2;
    }

    ui_proc_5_frame(&ui_g_Ungroup_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Ungroup_0, sizeof(ui_g_Ungroup_0));
}

void _ui_remove_g_Ungroup_0() {
    for (int i = 0; i < 5; i++) {
        ui_g_Ungroup_0.data[i].operate_type = 3;
    }

    ui_proc_5_frame(&ui_g_Ungroup_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Ungroup_0, sizeof(ui_g_Ungroup_0));
}

void ui_init_g_Ungroup()
{
    _ui_init_g_Ungroup_0();
}

void ui_update_g_Ungroup()
{
    _ui_update_g_Ungroup_0();
}

void ui_remove_g_Ungroup()
{
    _ui_remove_g_Ungroup_0();
}

ui_5_frame_t ui_g_dynamic1_0;

ui_interface_rect_t *ui_g_dynamic1_spin_state = (ui_interface_rect_t *)&(ui_g_dynamic1_0.data[0]);
ui_interface_rect_t *ui_g_dynamic1_aiming_state = (ui_interface_rect_t *)&(ui_g_dynamic1_0.data[1]);
ui_interface_rect_t *ui_g_dynamic1_shooting_state = (ui_interface_rect_t *)&(ui_g_dynamic1_0.data[2]);
ui_interface_rect_t *ui_g_dynamic1_lock_state = (ui_interface_rect_t *)&(ui_g_dynamic1_0.data[3]);
ui_interface_rect_t *ui_g_dynamic1_friction_state = (ui_interface_rect_t *)&(ui_g_dynamic1_0.data[4]);

void _ui_init_g_dynamic1_0()
{
    for (int i = 0; i < 5; i++)
    {
        ui_g_dynamic1_0.data[i].figure_name[0] = 0;
        ui_g_dynamic1_0.data[i].figure_name[1] = 1;
        ui_g_dynamic1_0.data[i].figure_name[2] = i + 0;
        ui_g_dynamic1_0.data[i].operate_type = 1;
    }
    for (int i = 5; i < 5; i++)
    {
        ui_g_dynamic1_0.data[i].operate_type = 0;
    }

    ui_g_dynamic1_shooting_state->figure_type = 1;
    ui_g_dynamic1_shooting_state->operate_type = 1;
    ui_g_dynamic1_shooting_state->layer = 1;
    ui_g_dynamic1_shooting_state->color = 8;
    ui_g_dynamic1_shooting_state->start_x = 1860;
    ui_g_dynamic1_shooting_state->start_y = 518;
    ui_g_dynamic1_shooting_state->width = 20;
    ui_g_dynamic1_shooting_state->end_x = 1875;
    ui_g_dynamic1_shooting_state->end_y = 533;

    ui_g_dynamic1_lock_state->figure_type = 1;
    ui_g_dynamic1_lock_state->operate_type = 1;
    ui_g_dynamic1_lock_state->layer = 2;
    ui_g_dynamic1_lock_state->color = 8;
    ui_g_dynamic1_lock_state->start_x = 1860;
    ui_g_dynamic1_lock_state->start_y = 478;
    ui_g_dynamic1_lock_state->width = 20;
    ui_g_dynamic1_lock_state->end_x = 1875;
    ui_g_dynamic1_lock_state->end_y = 493;

    ui_g_dynamic1_friction_state->figure_type = 1;
    ui_g_dynamic1_friction_state->operate_type = 1;
    ui_g_dynamic1_friction_state->layer = 3;
    ui_g_dynamic1_friction_state->color = 8;
    ui_g_dynamic1_friction_state->start_x = 1860;
    ui_g_dynamic1_friction_state->start_y = 438;
    ui_g_dynamic1_friction_state->width = 20;
    ui_g_dynamic1_friction_state->end_x = 1875;
    ui_g_dynamic1_friction_state->end_y = 453;

    ui_g_dynamic1_spin_state->figure_type = 1;
    ui_g_dynamic1_spin_state->operate_type = 1;
    ui_g_dynamic1_spin_state->layer = 4;
    ui_g_dynamic1_spin_state->color = 8;
    ui_g_dynamic1_spin_state->start_x = 1860;
    ui_g_dynamic1_spin_state->start_y = 398;
    ui_g_dynamic1_spin_state->width = 20;
    ui_g_dynamic1_spin_state->end_x = 1875;
    ui_g_dynamic1_spin_state->end_y = 413;

    ui_g_dynamic1_aiming_state->figure_type = 1;
    ui_g_dynamic1_aiming_state->operate_type = 1;
    ui_g_dynamic1_aiming_state->layer = 5;
    ui_g_dynamic1_aiming_state->color = 8;
    ui_g_dynamic1_aiming_state->start_x = 1860;
    ui_g_dynamic1_aiming_state->start_y = 358;
    ui_g_dynamic1_aiming_state->width = 20;
    ui_g_dynamic1_aiming_state->end_x = 1875;
    ui_g_dynamic1_aiming_state->end_y = 373;

    ui_proc_5_frame(&ui_g_dynamic1_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic1_0, sizeof(ui_g_dynamic1_0));
}

void _ui_update_g_dynamic1_0()
{
    for (int i = 0; i < 5; i++)
    {
        ui_g_dynamic1_0.data[i].operate_type = 2;
    }

    ui_proc_5_frame(&ui_g_dynamic1_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic1_0, sizeof(ui_g_dynamic1_0));
}

void _ui_remove_g_dynamic1_0()
{
    for (int i = 0; i < 5; i++)
    {
        ui_g_dynamic1_0.data[i].operate_type = 3;
    }

    ui_proc_5_frame(&ui_g_dynamic1_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic1_0, sizeof(ui_g_dynamic1_0));
}

void ui_init_g_dynamic1()
{
    _ui_init_g_dynamic1_0();
}

void ui_update_g_dynamic1()
{
    _ui_update_g_dynamic1_0();
}

void ui_remove_g_dynamic1()
{
    _ui_remove_g_dynamic1_0();
}

ui_5_frame_t ui_g_dynamic2_0;

ui_interface_number_t *ui_g_dynamic2_yaw_float = (ui_interface_number_t *)&(ui_g_dynamic2_0.data[0]);
ui_interface_number_t *ui_g_dynamic2_pitch_float = (ui_interface_number_t *)&(ui_g_dynamic2_0.data[1]);
ui_interface_number_t *ui_g_dynamic2_roll_float = (ui_interface_number_t *)&(ui_g_dynamic2_0.data[2]);
ui_interface_number_t *ui_g_dynamic2_supercap_float = (ui_interface_number_t *)&(ui_g_dynamic2_0.data[3]);
ui_interface_line_t *ui_g_dynamic2_scapline = (ui_interface_line_t*)&(ui_g_dynamic2_0.data[4]);

void _ui_init_g_dynamic2_0()
{
    for (int i = 0; i < 5; i++)
    {
        ui_g_dynamic2_0.data[i].figure_name[0] = 0;
        ui_g_dynamic2_0.data[i].figure_name[1] = 2;
        ui_g_dynamic2_0.data[i].figure_name[2] = i + 0;
        ui_g_dynamic2_0.data[i].operate_type = 1;
    }
    for (int i = 4; i < 5; i++)
    {
        ui_g_dynamic2_0.data[i].operate_type = 0;
    }

    ui_g_dynamic2_yaw_float->figure_type = 5;
    ui_g_dynamic2_yaw_float->operate_type = 1;
    ui_g_dynamic2_yaw_float->layer = 0;
    ui_g_dynamic2_yaw_float->color = 0;
    ui_g_dynamic2_yaw_float->start_x = 142;
    ui_g_dynamic2_yaw_float->start_y = 841;
    ui_g_dynamic2_yaw_float->width = 2;
    ui_g_dynamic2_yaw_float->font_size = 20;
    ui_g_dynamic2_yaw_float->number = 123450;

    ui_g_dynamic2_pitch_float->figure_type = 5;
    ui_g_dynamic2_pitch_float->operate_type = 1;
    ui_g_dynamic2_pitch_float->layer = 0;
    ui_g_dynamic2_pitch_float->color = 0;
    ui_g_dynamic2_pitch_float->start_x = 142;
    ui_g_dynamic2_pitch_float->start_y = 802;
    ui_g_dynamic2_pitch_float->width = 2;
    ui_g_dynamic2_pitch_float->font_size = 20;
    ui_g_dynamic2_pitch_float->number = 12345;

    ui_g_dynamic2_roll_float->figure_type = 5;
    ui_g_dynamic2_roll_float->operate_type = 1;
    ui_g_dynamic2_roll_float->layer = 0;
    ui_g_dynamic2_roll_float->color = 0;
    ui_g_dynamic2_roll_float->start_x = 154;
    ui_g_dynamic2_roll_float->start_y = 289;
    ui_g_dynamic2_roll_float->width = 2;
    ui_g_dynamic2_roll_float->font_size = 20;
    ui_g_dynamic2_roll_float->number = 12345;

    ui_g_dynamic2_supercap_float->figure_type = 5;
    ui_g_dynamic2_supercap_float->operate_type = 1;
    ui_g_dynamic2_supercap_float->layer = 0;
    ui_g_dynamic2_supercap_float->color = 0;
    ui_g_dynamic2_supercap_float->start_x = 1145;
    ui_g_dynamic2_supercap_float->start_y = 85;
    ui_g_dynamic2_supercap_float->width = 2;
    ui_g_dynamic2_supercap_float->font_size = 20;
    ui_g_dynamic2_supercap_float->number = 12345;

    ui_g_dynamic2_scapline->figure_type = 0;
    ui_g_dynamic2_scapline->operate_type = 1;
    ui_g_dynamic2_scapline->layer = 0;
    ui_g_dynamic2_scapline->color = 2;
    ui_g_dynamic2_scapline->start_x = 780;
    ui_g_dynamic2_scapline->start_y = 74;
    ui_g_dynamic2_scapline->width = 8;
    ui_g_dynamic2_scapline->end_x = 1101;
    ui_g_dynamic2_scapline->end_y = 74;

    ui_proc_5_frame(&ui_g_dynamic2_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic2_0, sizeof(ui_g_dynamic2_0));
}

void _ui_update_g_dynamic2_0()
{
    for (int i = 0; i < 5; i++)
    {
        ui_g_dynamic2_0.data[i].operate_type = 2;
    }

    ui_proc_5_frame(&ui_g_dynamic2_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic2_0, sizeof(ui_g_dynamic2_0));
}

void _ui_remove_g_dynamic2_0()
{
    for (int i = 0; i < 5; i++)
    {
        ui_g_dynamic2_0.data[i].operate_type = 3;
    }

    ui_proc_5_frame(&ui_g_dynamic2_0);
    SEND_MESSAGE((uint8_t *)&ui_g_dynamic2_0, sizeof(ui_g_dynamic2_0));
}

void ui_init_g_dynamic2()
{
    _ui_init_g_dynamic2_0();
}

void ui_update_g_dynamic2()
{
    _ui_update_g_dynamic2_0();
}

void ui_remove_g_dynamic2()
{
    _ui_remove_g_dynamic2_0();
}

ui_string_frame_t ui_g_text1_0;
ui_interface_string_t *ui_g_text1_yaw = &(ui_g_text1_0.option);

void _ui_init_g_text1_0()
{
    ui_g_text1_0.option.figure_name[0] = 0;
    ui_g_text1_0.option.figure_name[1] = 3;
    ui_g_text1_0.option.figure_name[2] = 0;
    ui_g_text1_0.option.operate_type = 1;

    ui_g_text1_yaw->figure_type = 7;
    ui_g_text1_yaw->operate_type = 1;
    ui_g_text1_yaw->layer = 0;
    ui_g_text1_yaw->color = 0;
    ui_g_text1_yaw->start_x = 47;
    ui_g_text1_yaw->start_y = 841;
    ui_g_text1_yaw->width = 2;
    ui_g_text1_yaw->font_size = 20;
    ui_g_text1_yaw->str_length = 4;
    strcpy(ui_g_text1_yaw->string, "yaw:");

    ui_proc_string_frame(&ui_g_text1_0);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_0, sizeof(ui_g_text1_0));
}

void _ui_update_g_text1_0()
{
    ui_g_text1_0.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text1_0);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_0, sizeof(ui_g_text1_0));
}

void _ui_remove_g_text1_0()
{
    ui_g_text1_0.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text1_0);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_0, sizeof(ui_g_text1_0));
}
ui_string_frame_t ui_g_text1_1;
ui_interface_string_t *ui_g_text1_pitch = &(ui_g_text1_1.option);

void _ui_init_g_text1_1()
{
    ui_g_text1_1.option.figure_name[0] = 0;
    ui_g_text1_1.option.figure_name[1] = 3;
    ui_g_text1_1.option.figure_name[2] = 1;
    ui_g_text1_1.option.operate_type = 1;

    ui_g_text1_pitch->figure_type = 7;
    ui_g_text1_pitch->operate_type = 1;
    ui_g_text1_pitch->layer = 0;
    ui_g_text1_pitch->color = 0;
    ui_g_text1_pitch->start_x = 7;
    ui_g_text1_pitch->start_y = 802;
    ui_g_text1_pitch->width = 2;
    ui_g_text1_pitch->font_size = 20;
    ui_g_text1_pitch->str_length = 6;
    strcpy(ui_g_text1_pitch->string, "Pitch:");

    ui_proc_string_frame(&ui_g_text1_1);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_1, sizeof(ui_g_text1_1));
}

void _ui_update_g_text1_1()
{
    ui_g_text1_1.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text1_1);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_1, sizeof(ui_g_text1_1));
}

void _ui_remove_g_text1_1()
{
    ui_g_text1_1.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text1_1);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_1, sizeof(ui_g_text1_1));
}
ui_string_frame_t ui_g_text1_2;
ui_interface_string_t *ui_g_text1_roll = &(ui_g_text1_2.option);

void _ui_init_g_text1_2()
{
    ui_g_text1_2.option.figure_name[0] = 0;
    ui_g_text1_2.option.figure_name[1] = 3;
    ui_g_text1_2.option.figure_name[2] = 2;
    ui_g_text1_2.option.operate_type = 1;

    ui_g_text1_roll->figure_type = 7;
    ui_g_text1_roll->operate_type = 1;
    ui_g_text1_roll->layer = 0;
    ui_g_text1_roll->color = 0;
    ui_g_text1_roll->start_x = 28;
    ui_g_text1_roll->start_y = 764;
    ui_g_text1_roll->width = 2;
    ui_g_text1_roll->font_size = 20;
    ui_g_text1_roll->str_length = 5;
    strcpy(ui_g_text1_roll->string, "roll:");

    ui_proc_string_frame(&ui_g_text1_2);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_2, sizeof(ui_g_text1_2));
}

void _ui_update_g_text1_2()
{
    ui_g_text1_2.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text1_2);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_2, sizeof(ui_g_text1_2));
}

void _ui_remove_g_text1_2()
{
    ui_g_text1_2.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text1_2);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_2, sizeof(ui_g_text1_2));
}
ui_string_frame_t ui_g_text1_3;
ui_interface_string_t *ui_g_text1_cap = &(ui_g_text1_3.option);

void _ui_init_g_text1_3()
{
    ui_g_text1_3.option.figure_name[0] = 0;
    ui_g_text1_3.option.figure_name[1] = 3;
    ui_g_text1_3.option.figure_name[2] = 3;
    ui_g_text1_3.option.operate_type = 1;

    ui_g_text1_cap->figure_type = 7;
    ui_g_text1_cap->operate_type = 1;
    ui_g_text1_cap->layer = 0;
    ui_g_text1_cap->color = 0;
    ui_g_text1_cap->start_x = 678;
    ui_g_text1_cap->start_y = 85;
    ui_g_text1_cap->width = 2;
    ui_g_text1_cap->font_size = 20;
    ui_g_text1_cap->str_length = 5;
    strcpy(ui_g_text1_cap->string, "scap:");

    ui_proc_string_frame(&ui_g_text1_3);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_3, sizeof(ui_g_text1_3));
}

void _ui_update_g_text1_3()
{
    ui_g_text1_3.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text1_3);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_3, sizeof(ui_g_text1_3));
}

void _ui_remove_g_text1_3()
{
    ui_g_text1_3.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text1_3);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_3, sizeof(ui_g_text1_3));
}

ui_1_frame_t ui_g_text1_4;
ui_interface_rect_t *ui_g_text1_scap = (ui_interface_rect_t *)&(ui_g_text1_4.data[0]);

void _ui_init_g_text1_4() {
    for (int i = 0; i < 1; i++) {
        ui_g_text1_4.data[i].figure_name[0] = 0;
        ui_g_text1_4.data[i].figure_name[1] = 3;
        ui_g_text1_4.data[i].figure_name[2] = i + 4;
        ui_g_text1_4.data[i].operate_type = 1;
    }
    for (int i = 1; i < 1; i++) {
        ui_g_text1_4.data[i].operate_type = 0;
    }

    ui_g_text1_scap->figure_type = 1;
    ui_g_text1_scap->operate_type = 1;
    ui_g_text1_scap->layer = 0;
    ui_g_text1_scap->color = 0;
    ui_g_text1_scap->start_x = 780;
    ui_g_text1_scap->start_y = 70;
    ui_g_text1_scap->width = 2;
    ui_g_text1_scap->end_x = 1140;
    ui_g_text1_scap->end_y = 80;


    ui_proc_1_frame(&ui_g_text1_4);
    SEND_MESSAGE((uint8_t *) &ui_g_text1_4, sizeof(ui_g_text1_4));
}

void _ui_update_g_text1_4()
{
    for (int i = 0; i < 1; i++)
    {
        ui_g_text1_4.data[i].operate_type = 2;
    }

    ui_proc_1_frame(&ui_g_text1_4);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_4, sizeof(ui_g_text1_4));
}

void _ui_remove_g_text1_4()
{
    for (int i = 0; i < 1; i++)
    {
        ui_g_text1_4.data[i].operate_type = 3;
    }

    ui_proc_1_frame(&ui_g_text1_4);
    SEND_MESSAGE((uint8_t *)&ui_g_text1_4, sizeof(ui_g_text1_4));
}

void ui_init_g_text1()
{
    _ui_init_g_text1_0();
    _ui_init_g_text1_1();
    // _ui_init_g_text1_2();
    _ui_init_g_text1_3();
    _ui_init_g_text1_4();
}

void ui_update_g_text1()
{
    _ui_update_g_text1_0();
    _ui_update_g_text1_1();
    // _ui_update_g_text1_2();
    _ui_update_g_text1_3();
    _ui_update_g_text1_4();
}

void ui_remove_g_text1()
{
    _ui_remove_g_text1_0();
    _ui_remove_g_text1_1();
    // _ui_remove_g_text1_2();
    _ui_remove_g_text1_3();
    _ui_remove_g_text1_4();
}

ui_string_frame_t ui_g_text2_0;
ui_interface_string_t *ui_g_text2_lock = &(ui_g_text2_0.option);

void _ui_init_g_text2_0()
{
    ui_g_text2_0.option.figure_name[0] = 0;
    ui_g_text2_0.option.figure_name[1] = 4;
    ui_g_text2_0.option.figure_name[2] = 0;
    ui_g_text2_0.option.operate_type = 1;

    ui_g_text2_lock->figure_type = 7;
    ui_g_text2_lock->operate_type = 1;
    ui_g_text2_lock->layer = 0;
    ui_g_text2_lock->color = 0;
    ui_g_text2_lock->start_x = 1765;
    ui_g_text2_lock->start_y = 497;
    ui_g_text2_lock->width = 2;
    ui_g_text2_lock->font_size = 20;
    ui_g_text2_lock->str_length = 5;
    strcpy(ui_g_text2_lock->string, "lock:");

    ui_proc_string_frame(&ui_g_text2_0);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_0, sizeof(ui_g_text2_0));
}

void _ui_update_g_text2_0()
{
    ui_g_text2_0.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text2_0);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_0, sizeof(ui_g_text2_0));
}

void _ui_remove_g_text2_0()
{
    ui_g_text2_0.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text2_0);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_0, sizeof(ui_g_text2_0));
}
ui_string_frame_t ui_g_text2_1;
ui_interface_string_t *ui_g_text2_fiction = &(ui_g_text2_1.option);

void _ui_init_g_text2_1()
{
    ui_g_text2_1.option.figure_name[0] = 0;
    ui_g_text2_1.option.figure_name[1] = 4;
    ui_g_text2_1.option.figure_name[2] = 1;
    ui_g_text2_1.option.operate_type = 1;

    ui_g_text2_fiction->figure_type = 7;
    ui_g_text2_fiction->operate_type = 1;
    ui_g_text2_fiction->layer = 0;
    ui_g_text2_fiction->color = 0;
    ui_g_text2_fiction->start_x = 1765;
    ui_g_text2_fiction->start_y = 457;
    ui_g_text2_fiction->width = 2;
    ui_g_text2_fiction->font_size = 20;
    ui_g_text2_fiction->str_length = 5;
    strcpy(ui_g_text2_fiction->string, "Fric:");

    ui_proc_string_frame(&ui_g_text2_1);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_1, sizeof(ui_g_text2_1));
}

void _ui_update_g_text2_1()
{
    ui_g_text2_1.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text2_1);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_1, sizeof(ui_g_text2_1));
}

void _ui_remove_g_text2_1()
{
    ui_g_text2_1.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text2_1);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_1, sizeof(ui_g_text2_1));
}
ui_string_frame_t ui_g_text2_2;
ui_interface_string_t *ui_g_text2_spin = &(ui_g_text2_2.option);

void _ui_init_g_text2_2()
{
    ui_g_text2_2.option.figure_name[0] = 0;
    ui_g_text2_2.option.figure_name[1] = 4;
    ui_g_text2_2.option.figure_name[2] = 2;
    ui_g_text2_2.option.operate_type = 1;

    ui_g_text2_spin->figure_type = 7;
    ui_g_text2_spin->operate_type = 1;
    ui_g_text2_spin->layer = 0;
    ui_g_text2_spin->color = 0;
    ui_g_text2_spin->start_x = 1765;
    ui_g_text2_spin->start_y = 417;
    ui_g_text2_spin->width = 2;
    ui_g_text2_spin->font_size = 20;
    ui_g_text2_spin->str_length = 5;
    strcpy(ui_g_text2_spin->string, "Spin:");

    ui_proc_string_frame(&ui_g_text2_2);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_2, sizeof(ui_g_text2_2));
}

void _ui_update_g_text2_2()
{
    ui_g_text2_2.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text2_2);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_2, sizeof(ui_g_text2_2));
}

void _ui_remove_g_text2_2()
{
    ui_g_text2_2.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text2_2);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_2, sizeof(ui_g_text2_2));
}
ui_string_frame_t ui_g_text2_3;
ui_interface_string_t *ui_g_text2_aimi = &(ui_g_text2_3.option);

void _ui_init_g_text2_3()
{
    ui_g_text2_3.option.figure_name[0] = 0;
    ui_g_text2_3.option.figure_name[1] = 4;
    ui_g_text2_3.option.figure_name[2] = 3;
    ui_g_text2_3.option.operate_type = 1;

    ui_g_text2_aimi->figure_type = 7;
    ui_g_text2_aimi->operate_type = 1;
    ui_g_text2_aimi->layer = 0;
    ui_g_text2_aimi->color = 0;
    ui_g_text2_aimi->start_x = 1765;
    ui_g_text2_aimi->start_y = 377;
    ui_g_text2_aimi->width = 2;
    ui_g_text2_aimi->font_size = 20;
    ui_g_text2_aimi->str_length = 5;
    strcpy(ui_g_text2_aimi->string, "aimi:");

    ui_proc_string_frame(&ui_g_text2_3);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_3, sizeof(ui_g_text2_3));
}

void _ui_update_g_text2_3()
{
    ui_g_text2_3.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text2_3);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_3, sizeof(ui_g_text2_3));
}

void _ui_remove_g_text2_3()
{
    ui_g_text2_3.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text2_3);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_3, sizeof(ui_g_text2_3));
}
ui_string_frame_t ui_g_text2_4;
ui_interface_string_t *ui_g_text2_shoot = &(ui_g_text2_4.option);

void _ui_init_g_text2_4()
{
    ui_g_text2_4.option.figure_name[0] = 0;
    ui_g_text2_4.option.figure_name[1] = 4;
    ui_g_text2_4.option.figure_name[2] = 4;
    ui_g_text2_4.option.operate_type = 1;

    ui_g_text2_shoot->figure_type = 7;
    ui_g_text2_shoot->operate_type = 1;
    ui_g_text2_shoot->layer = 0;
    ui_g_text2_shoot->color = 0;
    ui_g_text2_shoot->start_x = 1765;
    ui_g_text2_shoot->start_y = 537;
    ui_g_text2_shoot->width = 2;
    ui_g_text2_shoot->font_size = 20;
    ui_g_text2_shoot->str_length = 5;
    strcpy(ui_g_text2_shoot->string, "Shot:");

    ui_proc_string_frame(&ui_g_text2_4);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_4, sizeof(ui_g_text2_4));
}

void _ui_update_g_text2_4()
{
    ui_g_text2_4.option.operate_type = 2;

    ui_proc_string_frame(&ui_g_text2_4);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_4, sizeof(ui_g_text2_4));
}

void _ui_remove_g_text2_4()
{
    ui_g_text2_4.option.operate_type = 3;

    ui_proc_string_frame(&ui_g_text2_4);
    SEND_MESSAGE((uint8_t *)&ui_g_text2_4, sizeof(ui_g_text2_4));
}

void ui_init_g_text2()
{
    _ui_init_g_text2_0();
    _ui_init_g_text2_1();
    _ui_init_g_text2_2();
    _ui_init_g_text2_3();
    _ui_init_g_text2_4();
}

void ui_update_g_text2()
{
    _ui_update_g_text2_0();
    _ui_update_g_text2_1();
    _ui_update_g_text2_2();
    _ui_update_g_text2_3();
    _ui_update_g_text2_4();
}

void ui_remove_g_text2()
{
    _ui_remove_g_text2_0();
    _ui_remove_g_text2_1();
    _ui_remove_g_text2_2();
    _ui_remove_g_text2_3();
    _ui_remove_g_text2_4();
}
