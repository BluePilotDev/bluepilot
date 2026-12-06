#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_8103268452349598751);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6690850611443897520);
void pose_H_mod_fun(double *state, double *out_4171848068364657623);
void pose_f_fun(double *state, double dt, double *out_585638171426643664);
void pose_F_fun(double *state, double dt, double *out_7349932319226916639);
void pose_h_4(double *state, double *unused, double *out_4584591657819233036);
void pose_H_4(double *state, double *unused, double *out_1019931527634906188);
void pose_h_10(double *state, double *unused, double *out_1380053579547500222);
void pose_H_10(double *state, double *unused, double *out_3709435454553678736);
void pose_h_13(double *state, double *unused, double *out_4566442779732991046);
void pose_H_13(double *state, double *unused, double *out_4232205352967238989);
void pose_h_14(double *state, double *unused, double *out_645314204552090307);
void pose_H_14(double *state, double *unused, double *out_4983172383974390717);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}