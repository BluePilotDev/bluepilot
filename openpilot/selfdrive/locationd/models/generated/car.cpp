#include "car.h"

namespace {
#define DIM 9
#define EDIM 9
#define MEDIM 9
typedef void (*Hfun)(double *, double *, double *);

double rotational_inertia;

void set_rotational_inertia(double x){ rotational_inertia = x;}

double center_to_front;

void set_center_to_front(double x){ center_to_front = x;}

double center_to_rear;

void set_center_to_rear(double x){ center_to_rear = x;}

double stiffness_front;

void set_stiffness_front(double x){ stiffness_front = x;}

double stiffness_rear;

void set_stiffness_rear(double x){ stiffness_rear = x;}
const static double MAHA_THRESH_25 = 3.8414588206941227;
const static double MAHA_THRESH_24 = 5.991464547107981;
const static double MAHA_THRESH_30 = 3.8414588206941227;
const static double MAHA_THRESH_26 = 3.8414588206941227;
const static double MAHA_THRESH_27 = 3.8414588206941227;
const static double MAHA_THRESH_29 = 3.8414588206941227;
const static double MAHA_THRESH_28 = 3.8414588206941227;
const static double MAHA_THRESH_31 = 3.8414588206941227;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_1562369489104170910) {
   out_1562369489104170910[0] = delta_x[0] + nom_x[0];
   out_1562369489104170910[1] = delta_x[1] + nom_x[1];
   out_1562369489104170910[2] = delta_x[2] + nom_x[2];
   out_1562369489104170910[3] = delta_x[3] + nom_x[3];
   out_1562369489104170910[4] = delta_x[4] + nom_x[4];
   out_1562369489104170910[5] = delta_x[5] + nom_x[5];
   out_1562369489104170910[6] = delta_x[6] + nom_x[6];
   out_1562369489104170910[7] = delta_x[7] + nom_x[7];
   out_1562369489104170910[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_2106835489708787665) {
   out_2106835489708787665[0] = -nom_x[0] + true_x[0];
   out_2106835489708787665[1] = -nom_x[1] + true_x[1];
   out_2106835489708787665[2] = -nom_x[2] + true_x[2];
   out_2106835489708787665[3] = -nom_x[3] + true_x[3];
   out_2106835489708787665[4] = -nom_x[4] + true_x[4];
   out_2106835489708787665[5] = -nom_x[5] + true_x[5];
   out_2106835489708787665[6] = -nom_x[6] + true_x[6];
   out_2106835489708787665[7] = -nom_x[7] + true_x[7];
   out_2106835489708787665[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_8616155197415482631) {
   out_8616155197415482631[0] = 1.0;
   out_8616155197415482631[1] = 0.0;
   out_8616155197415482631[2] = 0.0;
   out_8616155197415482631[3] = 0.0;
   out_8616155197415482631[4] = 0.0;
   out_8616155197415482631[5] = 0.0;
   out_8616155197415482631[6] = 0.0;
   out_8616155197415482631[7] = 0.0;
   out_8616155197415482631[8] = 0.0;
   out_8616155197415482631[9] = 0.0;
   out_8616155197415482631[10] = 1.0;
   out_8616155197415482631[11] = 0.0;
   out_8616155197415482631[12] = 0.0;
   out_8616155197415482631[13] = 0.0;
   out_8616155197415482631[14] = 0.0;
   out_8616155197415482631[15] = 0.0;
   out_8616155197415482631[16] = 0.0;
   out_8616155197415482631[17] = 0.0;
   out_8616155197415482631[18] = 0.0;
   out_8616155197415482631[19] = 0.0;
   out_8616155197415482631[20] = 1.0;
   out_8616155197415482631[21] = 0.0;
   out_8616155197415482631[22] = 0.0;
   out_8616155197415482631[23] = 0.0;
   out_8616155197415482631[24] = 0.0;
   out_8616155197415482631[25] = 0.0;
   out_8616155197415482631[26] = 0.0;
   out_8616155197415482631[27] = 0.0;
   out_8616155197415482631[28] = 0.0;
   out_8616155197415482631[29] = 0.0;
   out_8616155197415482631[30] = 1.0;
   out_8616155197415482631[31] = 0.0;
   out_8616155197415482631[32] = 0.0;
   out_8616155197415482631[33] = 0.0;
   out_8616155197415482631[34] = 0.0;
   out_8616155197415482631[35] = 0.0;
   out_8616155197415482631[36] = 0.0;
   out_8616155197415482631[37] = 0.0;
   out_8616155197415482631[38] = 0.0;
   out_8616155197415482631[39] = 0.0;
   out_8616155197415482631[40] = 1.0;
   out_8616155197415482631[41] = 0.0;
   out_8616155197415482631[42] = 0.0;
   out_8616155197415482631[43] = 0.0;
   out_8616155197415482631[44] = 0.0;
   out_8616155197415482631[45] = 0.0;
   out_8616155197415482631[46] = 0.0;
   out_8616155197415482631[47] = 0.0;
   out_8616155197415482631[48] = 0.0;
   out_8616155197415482631[49] = 0.0;
   out_8616155197415482631[50] = 1.0;
   out_8616155197415482631[51] = 0.0;
   out_8616155197415482631[52] = 0.0;
   out_8616155197415482631[53] = 0.0;
   out_8616155197415482631[54] = 0.0;
   out_8616155197415482631[55] = 0.0;
   out_8616155197415482631[56] = 0.0;
   out_8616155197415482631[57] = 0.0;
   out_8616155197415482631[58] = 0.0;
   out_8616155197415482631[59] = 0.0;
   out_8616155197415482631[60] = 1.0;
   out_8616155197415482631[61] = 0.0;
   out_8616155197415482631[62] = 0.0;
   out_8616155197415482631[63] = 0.0;
   out_8616155197415482631[64] = 0.0;
   out_8616155197415482631[65] = 0.0;
   out_8616155197415482631[66] = 0.0;
   out_8616155197415482631[67] = 0.0;
   out_8616155197415482631[68] = 0.0;
   out_8616155197415482631[69] = 0.0;
   out_8616155197415482631[70] = 1.0;
   out_8616155197415482631[71] = 0.0;
   out_8616155197415482631[72] = 0.0;
   out_8616155197415482631[73] = 0.0;
   out_8616155197415482631[74] = 0.0;
   out_8616155197415482631[75] = 0.0;
   out_8616155197415482631[76] = 0.0;
   out_8616155197415482631[77] = 0.0;
   out_8616155197415482631[78] = 0.0;
   out_8616155197415482631[79] = 0.0;
   out_8616155197415482631[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_4908094396147048102) {
   out_4908094396147048102[0] = state[0];
   out_4908094396147048102[1] = state[1];
   out_4908094396147048102[2] = state[2];
   out_4908094396147048102[3] = state[3];
   out_4908094396147048102[4] = state[4];
   out_4908094396147048102[5] = dt*(stiffness_front*(-state[2] - state[3] + state[7])*state[0]/state[1] + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/state[4] + ((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4])*state[6] - 9.8100000000000005*state[8]) + state[5];
   out_4908094396147048102[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_4908094396147048102[7] = state[7];
   out_4908094396147048102[8] = state[8];
}
void F_fun(double *state, double dt, double *out_8455523340559324220) {
   out_8455523340559324220[0] = 1;
   out_8455523340559324220[1] = 0;
   out_8455523340559324220[2] = 0;
   out_8455523340559324220[3] = 0;
   out_8455523340559324220[4] = 0;
   out_8455523340559324220[5] = 0;
   out_8455523340559324220[6] = 0;
   out_8455523340559324220[7] = 0;
   out_8455523340559324220[8] = 0;
   out_8455523340559324220[9] = 0;
   out_8455523340559324220[10] = 1;
   out_8455523340559324220[11] = 0;
   out_8455523340559324220[12] = 0;
   out_8455523340559324220[13] = 0;
   out_8455523340559324220[14] = 0;
   out_8455523340559324220[15] = 0;
   out_8455523340559324220[16] = 0;
   out_8455523340559324220[17] = 0;
   out_8455523340559324220[18] = 0;
   out_8455523340559324220[19] = 0;
   out_8455523340559324220[20] = 1;
   out_8455523340559324220[21] = 0;
   out_8455523340559324220[22] = 0;
   out_8455523340559324220[23] = 0;
   out_8455523340559324220[24] = 0;
   out_8455523340559324220[25] = 0;
   out_8455523340559324220[26] = 0;
   out_8455523340559324220[27] = 0;
   out_8455523340559324220[28] = 0;
   out_8455523340559324220[29] = 0;
   out_8455523340559324220[30] = 1;
   out_8455523340559324220[31] = 0;
   out_8455523340559324220[32] = 0;
   out_8455523340559324220[33] = 0;
   out_8455523340559324220[34] = 0;
   out_8455523340559324220[35] = 0;
   out_8455523340559324220[36] = 0;
   out_8455523340559324220[37] = 0;
   out_8455523340559324220[38] = 0;
   out_8455523340559324220[39] = 0;
   out_8455523340559324220[40] = 1;
   out_8455523340559324220[41] = 0;
   out_8455523340559324220[42] = 0;
   out_8455523340559324220[43] = 0;
   out_8455523340559324220[44] = 0;
   out_8455523340559324220[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/state[1] + (-stiffness_front - stiffness_rear)*state[5]/state[4] + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/state[4]);
   out_8455523340559324220[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/pow(state[1], 2);
   out_8455523340559324220[47] = -dt*stiffness_front*state[0]/state[1];
   out_8455523340559324220[48] = -dt*stiffness_front*state[0]/state[1];
   out_8455523340559324220[49] = dt*(-(-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/pow(state[4], 2) + (-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/pow(state[4], 2) - 1)*state[6]);
   out_8455523340559324220[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/state[4] + 1;
   out_8455523340559324220[51] = dt*((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4]);
   out_8455523340559324220[52] = dt*stiffness_front*state[0]/state[1];
   out_8455523340559324220[53] = -9.8100000000000005*dt;
   out_8455523340559324220[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_8455523340559324220[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_8455523340559324220[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_8455523340559324220[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_8455523340559324220[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_8455523340559324220[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_8455523340559324220[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_8455523340559324220[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_8455523340559324220[62] = 0;
   out_8455523340559324220[63] = 0;
   out_8455523340559324220[64] = 0;
   out_8455523340559324220[65] = 0;
   out_8455523340559324220[66] = 0;
   out_8455523340559324220[67] = 0;
   out_8455523340559324220[68] = 0;
   out_8455523340559324220[69] = 0;
   out_8455523340559324220[70] = 1;
   out_8455523340559324220[71] = 0;
   out_8455523340559324220[72] = 0;
   out_8455523340559324220[73] = 0;
   out_8455523340559324220[74] = 0;
   out_8455523340559324220[75] = 0;
   out_8455523340559324220[76] = 0;
   out_8455523340559324220[77] = 0;
   out_8455523340559324220[78] = 0;
   out_8455523340559324220[79] = 0;
   out_8455523340559324220[80] = 1;
}
void h_25(double *state, double *unused, double *out_8500815201273914948) {
   out_8500815201273914948[0] = state[6];
}
void H_25(double *state, double *unused, double *out_3712463372230817791) {
   out_3712463372230817791[0] = 0;
   out_3712463372230817791[1] = 0;
   out_3712463372230817791[2] = 0;
   out_3712463372230817791[3] = 0;
   out_3712463372230817791[4] = 0;
   out_3712463372230817791[5] = 0;
   out_3712463372230817791[6] = 1;
   out_3712463372230817791[7] = 0;
   out_3712463372230817791[8] = 0;
}
void h_24(double *state, double *unused, double *out_4871392657234361299) {
   out_4871392657234361299[0] = state[4];
   out_4871392657234361299[1] = state[5];
}
void H_24(double *state, double *unused, double *out_4109108676584677286) {
   out_4109108676584677286[0] = 0;
   out_4109108676584677286[1] = 0;
   out_4109108676584677286[2] = 0;
   out_4109108676584677286[3] = 0;
   out_4109108676584677286[4] = 1;
   out_4109108676584677286[5] = 0;
   out_4109108676584677286[6] = 0;
   out_4109108676584677286[7] = 0;
   out_4109108676584677286[8] = 0;
   out_4109108676584677286[9] = 0;
   out_4109108676584677286[10] = 0;
   out_4109108676584677286[11] = 0;
   out_4109108676584677286[12] = 0;
   out_4109108676584677286[13] = 0;
   out_4109108676584677286[14] = 1;
   out_4109108676584677286[15] = 0;
   out_4109108676584677286[16] = 0;
   out_4109108676584677286[17] = 0;
}
void h_30(double *state, double *unused, double *out_6308479344181614318) {
   out_6308479344181614318[0] = state[4];
}
void H_30(double *state, double *unused, double *out_1194130413723569164) {
   out_1194130413723569164[0] = 0;
   out_1194130413723569164[1] = 0;
   out_1194130413723569164[2] = 0;
   out_1194130413723569164[3] = 0;
   out_1194130413723569164[4] = 1;
   out_1194130413723569164[5] = 0;
   out_1194130413723569164[6] = 0;
   out_1194130413723569164[7] = 0;
   out_1194130413723569164[8] = 0;
}
void h_26(double *state, double *unused, double *out_7740312648246308286) {
   out_7740312648246308286[0] = state[7];
}
void H_26(double *state, double *unused, double *out_7453966691104874015) {
   out_7453966691104874015[0] = 0;
   out_7453966691104874015[1] = 0;
   out_7453966691104874015[2] = 0;
   out_7453966691104874015[3] = 0;
   out_7453966691104874015[4] = 0;
   out_7453966691104874015[5] = 0;
   out_7453966691104874015[6] = 0;
   out_7453966691104874015[7] = 1;
   out_7453966691104874015[8] = 0;
}
void h_27(double *state, double *unused, double *out_5464029149829582263) {
   out_5464029149829582263[0] = state[3];
}
void H_27(double *state, double *unused, double *out_3368893725523994075) {
   out_3368893725523994075[0] = 0;
   out_3368893725523994075[1] = 0;
   out_3368893725523994075[2] = 0;
   out_3368893725523994075[3] = 1;
   out_3368893725523994075[4] = 0;
   out_3368893725523994075[5] = 0;
   out_3368893725523994075[6] = 0;
   out_3368893725523994075[7] = 0;
   out_3368893725523994075[8] = 0;
}
void h_29(double *state, double *unused, double *out_5739223212114088152) {
   out_5739223212114088152[0] = state[1];
}
void H_29(double *state, double *unused, double *out_683899069409176980) {
   out_683899069409176980[0] = 0;
   out_683899069409176980[1] = 1;
   out_683899069409176980[2] = 0;
   out_683899069409176980[3] = 0;
   out_683899069409176980[4] = 0;
   out_683899069409176980[5] = 0;
   out_683899069409176980[6] = 0;
   out_683899069409176980[7] = 0;
   out_683899069409176980[8] = 0;
}
void h_28(double *state, double *unused, double *out_7981041656219123708) {
   out_7981041656219123708[0] = state[0];
}
void H_28(double *state, double *unused, double *out_5766298086478707554) {
   out_5766298086478707554[0] = 1;
   out_5766298086478707554[1] = 0;
   out_5766298086478707554[2] = 0;
   out_5766298086478707554[3] = 0;
   out_5766298086478707554[4] = 0;
   out_5766298086478707554[5] = 0;
   out_5766298086478707554[6] = 0;
   out_5766298086478707554[7] = 0;
   out_5766298086478707554[8] = 0;
}
void h_31(double *state, double *unused, double *out_1912987274797619785) {
   out_1912987274797619785[0] = state[8];
}
void H_31(double *state, double *unused, double *out_8080174793338225491) {
   out_8080174793338225491[0] = 0;
   out_8080174793338225491[1] = 0;
   out_8080174793338225491[2] = 0;
   out_8080174793338225491[3] = 0;
   out_8080174793338225491[4] = 0;
   out_8080174793338225491[5] = 0;
   out_8080174793338225491[6] = 0;
   out_8080174793338225491[7] = 0;
   out_8080174793338225491[8] = 1;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_25, H_25, NULL, in_z, in_R, in_ea, MAHA_THRESH_25);
}
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<2, 3, 0>(in_x, in_P, h_24, H_24, NULL, in_z, in_R, in_ea, MAHA_THRESH_24);
}
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_30, H_30, NULL, in_z, in_R, in_ea, MAHA_THRESH_30);
}
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_26, H_26, NULL, in_z, in_R, in_ea, MAHA_THRESH_26);
}
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_27, H_27, NULL, in_z, in_R, in_ea, MAHA_THRESH_27);
}
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_29, H_29, NULL, in_z, in_R, in_ea, MAHA_THRESH_29);
}
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_28, H_28, NULL, in_z, in_R, in_ea, MAHA_THRESH_28);
}
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_31, H_31, NULL, in_z, in_R, in_ea, MAHA_THRESH_31);
}
void car_err_fun(double *nom_x, double *delta_x, double *out_1562369489104170910) {
  err_fun(nom_x, delta_x, out_1562369489104170910);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_2106835489708787665) {
  inv_err_fun(nom_x, true_x, out_2106835489708787665);
}
void car_H_mod_fun(double *state, double *out_8616155197415482631) {
  H_mod_fun(state, out_8616155197415482631);
}
void car_f_fun(double *state, double dt, double *out_4908094396147048102) {
  f_fun(state,  dt, out_4908094396147048102);
}
void car_F_fun(double *state, double dt, double *out_8455523340559324220) {
  F_fun(state,  dt, out_8455523340559324220);
}
void car_h_25(double *state, double *unused, double *out_8500815201273914948) {
  h_25(state, unused, out_8500815201273914948);
}
void car_H_25(double *state, double *unused, double *out_3712463372230817791) {
  H_25(state, unused, out_3712463372230817791);
}
void car_h_24(double *state, double *unused, double *out_4871392657234361299) {
  h_24(state, unused, out_4871392657234361299);
}
void car_H_24(double *state, double *unused, double *out_4109108676584677286) {
  H_24(state, unused, out_4109108676584677286);
}
void car_h_30(double *state, double *unused, double *out_6308479344181614318) {
  h_30(state, unused, out_6308479344181614318);
}
void car_H_30(double *state, double *unused, double *out_1194130413723569164) {
  H_30(state, unused, out_1194130413723569164);
}
void car_h_26(double *state, double *unused, double *out_7740312648246308286) {
  h_26(state, unused, out_7740312648246308286);
}
void car_H_26(double *state, double *unused, double *out_7453966691104874015) {
  H_26(state, unused, out_7453966691104874015);
}
void car_h_27(double *state, double *unused, double *out_5464029149829582263) {
  h_27(state, unused, out_5464029149829582263);
}
void car_H_27(double *state, double *unused, double *out_3368893725523994075) {
  H_27(state, unused, out_3368893725523994075);
}
void car_h_29(double *state, double *unused, double *out_5739223212114088152) {
  h_29(state, unused, out_5739223212114088152);
}
void car_H_29(double *state, double *unused, double *out_683899069409176980) {
  H_29(state, unused, out_683899069409176980);
}
void car_h_28(double *state, double *unused, double *out_7981041656219123708) {
  h_28(state, unused, out_7981041656219123708);
}
void car_H_28(double *state, double *unused, double *out_5766298086478707554) {
  H_28(state, unused, out_5766298086478707554);
}
void car_h_31(double *state, double *unused, double *out_1912987274797619785) {
  h_31(state, unused, out_1912987274797619785);
}
void car_H_31(double *state, double *unused, double *out_8080174793338225491) {
  H_31(state, unused, out_8080174793338225491);
}
void car_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
void car_set_rotational_inertia(double x) {
  set_rotational_inertia(x);
}
void car_set_center_to_front(double x) {
  set_center_to_front(x);
}
void car_set_center_to_rear(double x) {
  set_center_to_rear(x);
}
void car_set_stiffness_front(double x) {
  set_stiffness_front(x);
}
void car_set_stiffness_rear(double x) {
  set_stiffness_rear(x);
}
}

const EKF car = {
  .name = "car",
  .kinds = { 25, 24, 30, 26, 27, 29, 28, 31 },
  .feature_kinds = {  },
  .f_fun = car_f_fun,
  .F_fun = car_F_fun,
  .err_fun = car_err_fun,
  .inv_err_fun = car_inv_err_fun,
  .H_mod_fun = car_H_mod_fun,
  .predict = car_predict,
  .hs = {
    { 25, car_h_25 },
    { 24, car_h_24 },
    { 30, car_h_30 },
    { 26, car_h_26 },
    { 27, car_h_27 },
    { 29, car_h_29 },
    { 28, car_h_28 },
    { 31, car_h_31 },
  },
  .Hs = {
    { 25, car_H_25 },
    { 24, car_H_24 },
    { 30, car_H_30 },
    { 26, car_H_26 },
    { 27, car_H_27 },
    { 29, car_H_29 },
    { 28, car_H_28 },
    { 31, car_H_31 },
  },
  .updates = {
    { 25, car_update_25 },
    { 24, car_update_24 },
    { 30, car_update_30 },
    { 26, car_update_26 },
    { 27, car_update_27 },
    { 29, car_update_29 },
    { 28, car_update_28 },
    { 31, car_update_31 },
  },
  .Hes = {
  },
  .sets = {
    { "rotational_inertia", car_set_rotational_inertia },
    { "center_to_front", car_set_center_to_front },
    { "center_to_rear", car_set_center_to_rear },
    { "stiffness_front", car_set_stiffness_front },
    { "stiffness_rear", car_set_stiffness_rear },
  },
  .extra_routines = {
  },
};

ekf_lib_init(car)
