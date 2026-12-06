#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_1562369489104170910);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_2106835489708787665);
void car_H_mod_fun(double *state, double *out_8616155197415482631);
void car_f_fun(double *state, double dt, double *out_4908094396147048102);
void car_F_fun(double *state, double dt, double *out_8455523340559324220);
void car_h_25(double *state, double *unused, double *out_8500815201273914948);
void car_H_25(double *state, double *unused, double *out_3712463372230817791);
void car_h_24(double *state, double *unused, double *out_4871392657234361299);
void car_H_24(double *state, double *unused, double *out_4109108676584677286);
void car_h_30(double *state, double *unused, double *out_6308479344181614318);
void car_H_30(double *state, double *unused, double *out_1194130413723569164);
void car_h_26(double *state, double *unused, double *out_7740312648246308286);
void car_H_26(double *state, double *unused, double *out_7453966691104874015);
void car_h_27(double *state, double *unused, double *out_5464029149829582263);
void car_H_27(double *state, double *unused, double *out_3368893725523994075);
void car_h_29(double *state, double *unused, double *out_5739223212114088152);
void car_H_29(double *state, double *unused, double *out_683899069409176980);
void car_h_28(double *state, double *unused, double *out_7981041656219123708);
void car_H_28(double *state, double *unused, double *out_5766298086478707554);
void car_h_31(double *state, double *unused, double *out_1912987274797619785);
void car_H_31(double *state, double *unused, double *out_8080174793338225491);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}