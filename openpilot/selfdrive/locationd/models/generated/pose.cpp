#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_8103268452349598751) {
   out_8103268452349598751[0] = delta_x[0] + nom_x[0];
   out_8103268452349598751[1] = delta_x[1] + nom_x[1];
   out_8103268452349598751[2] = delta_x[2] + nom_x[2];
   out_8103268452349598751[3] = delta_x[3] + nom_x[3];
   out_8103268452349598751[4] = delta_x[4] + nom_x[4];
   out_8103268452349598751[5] = delta_x[5] + nom_x[5];
   out_8103268452349598751[6] = delta_x[6] + nom_x[6];
   out_8103268452349598751[7] = delta_x[7] + nom_x[7];
   out_8103268452349598751[8] = delta_x[8] + nom_x[8];
   out_8103268452349598751[9] = delta_x[9] + nom_x[9];
   out_8103268452349598751[10] = delta_x[10] + nom_x[10];
   out_8103268452349598751[11] = delta_x[11] + nom_x[11];
   out_8103268452349598751[12] = delta_x[12] + nom_x[12];
   out_8103268452349598751[13] = delta_x[13] + nom_x[13];
   out_8103268452349598751[14] = delta_x[14] + nom_x[14];
   out_8103268452349598751[15] = delta_x[15] + nom_x[15];
   out_8103268452349598751[16] = delta_x[16] + nom_x[16];
   out_8103268452349598751[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_6690850611443897520) {
   out_6690850611443897520[0] = -nom_x[0] + true_x[0];
   out_6690850611443897520[1] = -nom_x[1] + true_x[1];
   out_6690850611443897520[2] = -nom_x[2] + true_x[2];
   out_6690850611443897520[3] = -nom_x[3] + true_x[3];
   out_6690850611443897520[4] = -nom_x[4] + true_x[4];
   out_6690850611443897520[5] = -nom_x[5] + true_x[5];
   out_6690850611443897520[6] = -nom_x[6] + true_x[6];
   out_6690850611443897520[7] = -nom_x[7] + true_x[7];
   out_6690850611443897520[8] = -nom_x[8] + true_x[8];
   out_6690850611443897520[9] = -nom_x[9] + true_x[9];
   out_6690850611443897520[10] = -nom_x[10] + true_x[10];
   out_6690850611443897520[11] = -nom_x[11] + true_x[11];
   out_6690850611443897520[12] = -nom_x[12] + true_x[12];
   out_6690850611443897520[13] = -nom_x[13] + true_x[13];
   out_6690850611443897520[14] = -nom_x[14] + true_x[14];
   out_6690850611443897520[15] = -nom_x[15] + true_x[15];
   out_6690850611443897520[16] = -nom_x[16] + true_x[16];
   out_6690850611443897520[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_4171848068364657623) {
   out_4171848068364657623[0] = 1.0;
   out_4171848068364657623[1] = 0.0;
   out_4171848068364657623[2] = 0.0;
   out_4171848068364657623[3] = 0.0;
   out_4171848068364657623[4] = 0.0;
   out_4171848068364657623[5] = 0.0;
   out_4171848068364657623[6] = 0.0;
   out_4171848068364657623[7] = 0.0;
   out_4171848068364657623[8] = 0.0;
   out_4171848068364657623[9] = 0.0;
   out_4171848068364657623[10] = 0.0;
   out_4171848068364657623[11] = 0.0;
   out_4171848068364657623[12] = 0.0;
   out_4171848068364657623[13] = 0.0;
   out_4171848068364657623[14] = 0.0;
   out_4171848068364657623[15] = 0.0;
   out_4171848068364657623[16] = 0.0;
   out_4171848068364657623[17] = 0.0;
   out_4171848068364657623[18] = 0.0;
   out_4171848068364657623[19] = 1.0;
   out_4171848068364657623[20] = 0.0;
   out_4171848068364657623[21] = 0.0;
   out_4171848068364657623[22] = 0.0;
   out_4171848068364657623[23] = 0.0;
   out_4171848068364657623[24] = 0.0;
   out_4171848068364657623[25] = 0.0;
   out_4171848068364657623[26] = 0.0;
   out_4171848068364657623[27] = 0.0;
   out_4171848068364657623[28] = 0.0;
   out_4171848068364657623[29] = 0.0;
   out_4171848068364657623[30] = 0.0;
   out_4171848068364657623[31] = 0.0;
   out_4171848068364657623[32] = 0.0;
   out_4171848068364657623[33] = 0.0;
   out_4171848068364657623[34] = 0.0;
   out_4171848068364657623[35] = 0.0;
   out_4171848068364657623[36] = 0.0;
   out_4171848068364657623[37] = 0.0;
   out_4171848068364657623[38] = 1.0;
   out_4171848068364657623[39] = 0.0;
   out_4171848068364657623[40] = 0.0;
   out_4171848068364657623[41] = 0.0;
   out_4171848068364657623[42] = 0.0;
   out_4171848068364657623[43] = 0.0;
   out_4171848068364657623[44] = 0.0;
   out_4171848068364657623[45] = 0.0;
   out_4171848068364657623[46] = 0.0;
   out_4171848068364657623[47] = 0.0;
   out_4171848068364657623[48] = 0.0;
   out_4171848068364657623[49] = 0.0;
   out_4171848068364657623[50] = 0.0;
   out_4171848068364657623[51] = 0.0;
   out_4171848068364657623[52] = 0.0;
   out_4171848068364657623[53] = 0.0;
   out_4171848068364657623[54] = 0.0;
   out_4171848068364657623[55] = 0.0;
   out_4171848068364657623[56] = 0.0;
   out_4171848068364657623[57] = 1.0;
   out_4171848068364657623[58] = 0.0;
   out_4171848068364657623[59] = 0.0;
   out_4171848068364657623[60] = 0.0;
   out_4171848068364657623[61] = 0.0;
   out_4171848068364657623[62] = 0.0;
   out_4171848068364657623[63] = 0.0;
   out_4171848068364657623[64] = 0.0;
   out_4171848068364657623[65] = 0.0;
   out_4171848068364657623[66] = 0.0;
   out_4171848068364657623[67] = 0.0;
   out_4171848068364657623[68] = 0.0;
   out_4171848068364657623[69] = 0.0;
   out_4171848068364657623[70] = 0.0;
   out_4171848068364657623[71] = 0.0;
   out_4171848068364657623[72] = 0.0;
   out_4171848068364657623[73] = 0.0;
   out_4171848068364657623[74] = 0.0;
   out_4171848068364657623[75] = 0.0;
   out_4171848068364657623[76] = 1.0;
   out_4171848068364657623[77] = 0.0;
   out_4171848068364657623[78] = 0.0;
   out_4171848068364657623[79] = 0.0;
   out_4171848068364657623[80] = 0.0;
   out_4171848068364657623[81] = 0.0;
   out_4171848068364657623[82] = 0.0;
   out_4171848068364657623[83] = 0.0;
   out_4171848068364657623[84] = 0.0;
   out_4171848068364657623[85] = 0.0;
   out_4171848068364657623[86] = 0.0;
   out_4171848068364657623[87] = 0.0;
   out_4171848068364657623[88] = 0.0;
   out_4171848068364657623[89] = 0.0;
   out_4171848068364657623[90] = 0.0;
   out_4171848068364657623[91] = 0.0;
   out_4171848068364657623[92] = 0.0;
   out_4171848068364657623[93] = 0.0;
   out_4171848068364657623[94] = 0.0;
   out_4171848068364657623[95] = 1.0;
   out_4171848068364657623[96] = 0.0;
   out_4171848068364657623[97] = 0.0;
   out_4171848068364657623[98] = 0.0;
   out_4171848068364657623[99] = 0.0;
   out_4171848068364657623[100] = 0.0;
   out_4171848068364657623[101] = 0.0;
   out_4171848068364657623[102] = 0.0;
   out_4171848068364657623[103] = 0.0;
   out_4171848068364657623[104] = 0.0;
   out_4171848068364657623[105] = 0.0;
   out_4171848068364657623[106] = 0.0;
   out_4171848068364657623[107] = 0.0;
   out_4171848068364657623[108] = 0.0;
   out_4171848068364657623[109] = 0.0;
   out_4171848068364657623[110] = 0.0;
   out_4171848068364657623[111] = 0.0;
   out_4171848068364657623[112] = 0.0;
   out_4171848068364657623[113] = 0.0;
   out_4171848068364657623[114] = 1.0;
   out_4171848068364657623[115] = 0.0;
   out_4171848068364657623[116] = 0.0;
   out_4171848068364657623[117] = 0.0;
   out_4171848068364657623[118] = 0.0;
   out_4171848068364657623[119] = 0.0;
   out_4171848068364657623[120] = 0.0;
   out_4171848068364657623[121] = 0.0;
   out_4171848068364657623[122] = 0.0;
   out_4171848068364657623[123] = 0.0;
   out_4171848068364657623[124] = 0.0;
   out_4171848068364657623[125] = 0.0;
   out_4171848068364657623[126] = 0.0;
   out_4171848068364657623[127] = 0.0;
   out_4171848068364657623[128] = 0.0;
   out_4171848068364657623[129] = 0.0;
   out_4171848068364657623[130] = 0.0;
   out_4171848068364657623[131] = 0.0;
   out_4171848068364657623[132] = 0.0;
   out_4171848068364657623[133] = 1.0;
   out_4171848068364657623[134] = 0.0;
   out_4171848068364657623[135] = 0.0;
   out_4171848068364657623[136] = 0.0;
   out_4171848068364657623[137] = 0.0;
   out_4171848068364657623[138] = 0.0;
   out_4171848068364657623[139] = 0.0;
   out_4171848068364657623[140] = 0.0;
   out_4171848068364657623[141] = 0.0;
   out_4171848068364657623[142] = 0.0;
   out_4171848068364657623[143] = 0.0;
   out_4171848068364657623[144] = 0.0;
   out_4171848068364657623[145] = 0.0;
   out_4171848068364657623[146] = 0.0;
   out_4171848068364657623[147] = 0.0;
   out_4171848068364657623[148] = 0.0;
   out_4171848068364657623[149] = 0.0;
   out_4171848068364657623[150] = 0.0;
   out_4171848068364657623[151] = 0.0;
   out_4171848068364657623[152] = 1.0;
   out_4171848068364657623[153] = 0.0;
   out_4171848068364657623[154] = 0.0;
   out_4171848068364657623[155] = 0.0;
   out_4171848068364657623[156] = 0.0;
   out_4171848068364657623[157] = 0.0;
   out_4171848068364657623[158] = 0.0;
   out_4171848068364657623[159] = 0.0;
   out_4171848068364657623[160] = 0.0;
   out_4171848068364657623[161] = 0.0;
   out_4171848068364657623[162] = 0.0;
   out_4171848068364657623[163] = 0.0;
   out_4171848068364657623[164] = 0.0;
   out_4171848068364657623[165] = 0.0;
   out_4171848068364657623[166] = 0.0;
   out_4171848068364657623[167] = 0.0;
   out_4171848068364657623[168] = 0.0;
   out_4171848068364657623[169] = 0.0;
   out_4171848068364657623[170] = 0.0;
   out_4171848068364657623[171] = 1.0;
   out_4171848068364657623[172] = 0.0;
   out_4171848068364657623[173] = 0.0;
   out_4171848068364657623[174] = 0.0;
   out_4171848068364657623[175] = 0.0;
   out_4171848068364657623[176] = 0.0;
   out_4171848068364657623[177] = 0.0;
   out_4171848068364657623[178] = 0.0;
   out_4171848068364657623[179] = 0.0;
   out_4171848068364657623[180] = 0.0;
   out_4171848068364657623[181] = 0.0;
   out_4171848068364657623[182] = 0.0;
   out_4171848068364657623[183] = 0.0;
   out_4171848068364657623[184] = 0.0;
   out_4171848068364657623[185] = 0.0;
   out_4171848068364657623[186] = 0.0;
   out_4171848068364657623[187] = 0.0;
   out_4171848068364657623[188] = 0.0;
   out_4171848068364657623[189] = 0.0;
   out_4171848068364657623[190] = 1.0;
   out_4171848068364657623[191] = 0.0;
   out_4171848068364657623[192] = 0.0;
   out_4171848068364657623[193] = 0.0;
   out_4171848068364657623[194] = 0.0;
   out_4171848068364657623[195] = 0.0;
   out_4171848068364657623[196] = 0.0;
   out_4171848068364657623[197] = 0.0;
   out_4171848068364657623[198] = 0.0;
   out_4171848068364657623[199] = 0.0;
   out_4171848068364657623[200] = 0.0;
   out_4171848068364657623[201] = 0.0;
   out_4171848068364657623[202] = 0.0;
   out_4171848068364657623[203] = 0.0;
   out_4171848068364657623[204] = 0.0;
   out_4171848068364657623[205] = 0.0;
   out_4171848068364657623[206] = 0.0;
   out_4171848068364657623[207] = 0.0;
   out_4171848068364657623[208] = 0.0;
   out_4171848068364657623[209] = 1.0;
   out_4171848068364657623[210] = 0.0;
   out_4171848068364657623[211] = 0.0;
   out_4171848068364657623[212] = 0.0;
   out_4171848068364657623[213] = 0.0;
   out_4171848068364657623[214] = 0.0;
   out_4171848068364657623[215] = 0.0;
   out_4171848068364657623[216] = 0.0;
   out_4171848068364657623[217] = 0.0;
   out_4171848068364657623[218] = 0.0;
   out_4171848068364657623[219] = 0.0;
   out_4171848068364657623[220] = 0.0;
   out_4171848068364657623[221] = 0.0;
   out_4171848068364657623[222] = 0.0;
   out_4171848068364657623[223] = 0.0;
   out_4171848068364657623[224] = 0.0;
   out_4171848068364657623[225] = 0.0;
   out_4171848068364657623[226] = 0.0;
   out_4171848068364657623[227] = 0.0;
   out_4171848068364657623[228] = 1.0;
   out_4171848068364657623[229] = 0.0;
   out_4171848068364657623[230] = 0.0;
   out_4171848068364657623[231] = 0.0;
   out_4171848068364657623[232] = 0.0;
   out_4171848068364657623[233] = 0.0;
   out_4171848068364657623[234] = 0.0;
   out_4171848068364657623[235] = 0.0;
   out_4171848068364657623[236] = 0.0;
   out_4171848068364657623[237] = 0.0;
   out_4171848068364657623[238] = 0.0;
   out_4171848068364657623[239] = 0.0;
   out_4171848068364657623[240] = 0.0;
   out_4171848068364657623[241] = 0.0;
   out_4171848068364657623[242] = 0.0;
   out_4171848068364657623[243] = 0.0;
   out_4171848068364657623[244] = 0.0;
   out_4171848068364657623[245] = 0.0;
   out_4171848068364657623[246] = 0.0;
   out_4171848068364657623[247] = 1.0;
   out_4171848068364657623[248] = 0.0;
   out_4171848068364657623[249] = 0.0;
   out_4171848068364657623[250] = 0.0;
   out_4171848068364657623[251] = 0.0;
   out_4171848068364657623[252] = 0.0;
   out_4171848068364657623[253] = 0.0;
   out_4171848068364657623[254] = 0.0;
   out_4171848068364657623[255] = 0.0;
   out_4171848068364657623[256] = 0.0;
   out_4171848068364657623[257] = 0.0;
   out_4171848068364657623[258] = 0.0;
   out_4171848068364657623[259] = 0.0;
   out_4171848068364657623[260] = 0.0;
   out_4171848068364657623[261] = 0.0;
   out_4171848068364657623[262] = 0.0;
   out_4171848068364657623[263] = 0.0;
   out_4171848068364657623[264] = 0.0;
   out_4171848068364657623[265] = 0.0;
   out_4171848068364657623[266] = 1.0;
   out_4171848068364657623[267] = 0.0;
   out_4171848068364657623[268] = 0.0;
   out_4171848068364657623[269] = 0.0;
   out_4171848068364657623[270] = 0.0;
   out_4171848068364657623[271] = 0.0;
   out_4171848068364657623[272] = 0.0;
   out_4171848068364657623[273] = 0.0;
   out_4171848068364657623[274] = 0.0;
   out_4171848068364657623[275] = 0.0;
   out_4171848068364657623[276] = 0.0;
   out_4171848068364657623[277] = 0.0;
   out_4171848068364657623[278] = 0.0;
   out_4171848068364657623[279] = 0.0;
   out_4171848068364657623[280] = 0.0;
   out_4171848068364657623[281] = 0.0;
   out_4171848068364657623[282] = 0.0;
   out_4171848068364657623[283] = 0.0;
   out_4171848068364657623[284] = 0.0;
   out_4171848068364657623[285] = 1.0;
   out_4171848068364657623[286] = 0.0;
   out_4171848068364657623[287] = 0.0;
   out_4171848068364657623[288] = 0.0;
   out_4171848068364657623[289] = 0.0;
   out_4171848068364657623[290] = 0.0;
   out_4171848068364657623[291] = 0.0;
   out_4171848068364657623[292] = 0.0;
   out_4171848068364657623[293] = 0.0;
   out_4171848068364657623[294] = 0.0;
   out_4171848068364657623[295] = 0.0;
   out_4171848068364657623[296] = 0.0;
   out_4171848068364657623[297] = 0.0;
   out_4171848068364657623[298] = 0.0;
   out_4171848068364657623[299] = 0.0;
   out_4171848068364657623[300] = 0.0;
   out_4171848068364657623[301] = 0.0;
   out_4171848068364657623[302] = 0.0;
   out_4171848068364657623[303] = 0.0;
   out_4171848068364657623[304] = 1.0;
   out_4171848068364657623[305] = 0.0;
   out_4171848068364657623[306] = 0.0;
   out_4171848068364657623[307] = 0.0;
   out_4171848068364657623[308] = 0.0;
   out_4171848068364657623[309] = 0.0;
   out_4171848068364657623[310] = 0.0;
   out_4171848068364657623[311] = 0.0;
   out_4171848068364657623[312] = 0.0;
   out_4171848068364657623[313] = 0.0;
   out_4171848068364657623[314] = 0.0;
   out_4171848068364657623[315] = 0.0;
   out_4171848068364657623[316] = 0.0;
   out_4171848068364657623[317] = 0.0;
   out_4171848068364657623[318] = 0.0;
   out_4171848068364657623[319] = 0.0;
   out_4171848068364657623[320] = 0.0;
   out_4171848068364657623[321] = 0.0;
   out_4171848068364657623[322] = 0.0;
   out_4171848068364657623[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_585638171426643664) {
   out_585638171426643664[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_585638171426643664[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_585638171426643664[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_585638171426643664[3] = dt*state[12] + state[3];
   out_585638171426643664[4] = dt*state[13] + state[4];
   out_585638171426643664[5] = dt*state[14] + state[5];
   out_585638171426643664[6] = state[6];
   out_585638171426643664[7] = state[7];
   out_585638171426643664[8] = state[8];
   out_585638171426643664[9] = state[9];
   out_585638171426643664[10] = state[10];
   out_585638171426643664[11] = state[11];
   out_585638171426643664[12] = state[12];
   out_585638171426643664[13] = state[13];
   out_585638171426643664[14] = state[14];
   out_585638171426643664[15] = state[15];
   out_585638171426643664[16] = state[16];
   out_585638171426643664[17] = state[17];
}
void F_fun(double *state, double dt, double *out_7349932319226916639) {
   out_7349932319226916639[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7349932319226916639[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7349932319226916639[2] = 0;
   out_7349932319226916639[3] = 0;
   out_7349932319226916639[4] = 0;
   out_7349932319226916639[5] = 0;
   out_7349932319226916639[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7349932319226916639[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7349932319226916639[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7349932319226916639[9] = 0;
   out_7349932319226916639[10] = 0;
   out_7349932319226916639[11] = 0;
   out_7349932319226916639[12] = 0;
   out_7349932319226916639[13] = 0;
   out_7349932319226916639[14] = 0;
   out_7349932319226916639[15] = 0;
   out_7349932319226916639[16] = 0;
   out_7349932319226916639[17] = 0;
   out_7349932319226916639[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7349932319226916639[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7349932319226916639[20] = 0;
   out_7349932319226916639[21] = 0;
   out_7349932319226916639[22] = 0;
   out_7349932319226916639[23] = 0;
   out_7349932319226916639[24] = 0;
   out_7349932319226916639[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7349932319226916639[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7349932319226916639[27] = 0;
   out_7349932319226916639[28] = 0;
   out_7349932319226916639[29] = 0;
   out_7349932319226916639[30] = 0;
   out_7349932319226916639[31] = 0;
   out_7349932319226916639[32] = 0;
   out_7349932319226916639[33] = 0;
   out_7349932319226916639[34] = 0;
   out_7349932319226916639[35] = 0;
   out_7349932319226916639[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7349932319226916639[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7349932319226916639[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7349932319226916639[39] = 0;
   out_7349932319226916639[40] = 0;
   out_7349932319226916639[41] = 0;
   out_7349932319226916639[42] = 0;
   out_7349932319226916639[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7349932319226916639[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7349932319226916639[45] = 0;
   out_7349932319226916639[46] = 0;
   out_7349932319226916639[47] = 0;
   out_7349932319226916639[48] = 0;
   out_7349932319226916639[49] = 0;
   out_7349932319226916639[50] = 0;
   out_7349932319226916639[51] = 0;
   out_7349932319226916639[52] = 0;
   out_7349932319226916639[53] = 0;
   out_7349932319226916639[54] = 0;
   out_7349932319226916639[55] = 0;
   out_7349932319226916639[56] = 0;
   out_7349932319226916639[57] = 1;
   out_7349932319226916639[58] = 0;
   out_7349932319226916639[59] = 0;
   out_7349932319226916639[60] = 0;
   out_7349932319226916639[61] = 0;
   out_7349932319226916639[62] = 0;
   out_7349932319226916639[63] = 0;
   out_7349932319226916639[64] = 0;
   out_7349932319226916639[65] = 0;
   out_7349932319226916639[66] = dt;
   out_7349932319226916639[67] = 0;
   out_7349932319226916639[68] = 0;
   out_7349932319226916639[69] = 0;
   out_7349932319226916639[70] = 0;
   out_7349932319226916639[71] = 0;
   out_7349932319226916639[72] = 0;
   out_7349932319226916639[73] = 0;
   out_7349932319226916639[74] = 0;
   out_7349932319226916639[75] = 0;
   out_7349932319226916639[76] = 1;
   out_7349932319226916639[77] = 0;
   out_7349932319226916639[78] = 0;
   out_7349932319226916639[79] = 0;
   out_7349932319226916639[80] = 0;
   out_7349932319226916639[81] = 0;
   out_7349932319226916639[82] = 0;
   out_7349932319226916639[83] = 0;
   out_7349932319226916639[84] = 0;
   out_7349932319226916639[85] = dt;
   out_7349932319226916639[86] = 0;
   out_7349932319226916639[87] = 0;
   out_7349932319226916639[88] = 0;
   out_7349932319226916639[89] = 0;
   out_7349932319226916639[90] = 0;
   out_7349932319226916639[91] = 0;
   out_7349932319226916639[92] = 0;
   out_7349932319226916639[93] = 0;
   out_7349932319226916639[94] = 0;
   out_7349932319226916639[95] = 1;
   out_7349932319226916639[96] = 0;
   out_7349932319226916639[97] = 0;
   out_7349932319226916639[98] = 0;
   out_7349932319226916639[99] = 0;
   out_7349932319226916639[100] = 0;
   out_7349932319226916639[101] = 0;
   out_7349932319226916639[102] = 0;
   out_7349932319226916639[103] = 0;
   out_7349932319226916639[104] = dt;
   out_7349932319226916639[105] = 0;
   out_7349932319226916639[106] = 0;
   out_7349932319226916639[107] = 0;
   out_7349932319226916639[108] = 0;
   out_7349932319226916639[109] = 0;
   out_7349932319226916639[110] = 0;
   out_7349932319226916639[111] = 0;
   out_7349932319226916639[112] = 0;
   out_7349932319226916639[113] = 0;
   out_7349932319226916639[114] = 1;
   out_7349932319226916639[115] = 0;
   out_7349932319226916639[116] = 0;
   out_7349932319226916639[117] = 0;
   out_7349932319226916639[118] = 0;
   out_7349932319226916639[119] = 0;
   out_7349932319226916639[120] = 0;
   out_7349932319226916639[121] = 0;
   out_7349932319226916639[122] = 0;
   out_7349932319226916639[123] = 0;
   out_7349932319226916639[124] = 0;
   out_7349932319226916639[125] = 0;
   out_7349932319226916639[126] = 0;
   out_7349932319226916639[127] = 0;
   out_7349932319226916639[128] = 0;
   out_7349932319226916639[129] = 0;
   out_7349932319226916639[130] = 0;
   out_7349932319226916639[131] = 0;
   out_7349932319226916639[132] = 0;
   out_7349932319226916639[133] = 1;
   out_7349932319226916639[134] = 0;
   out_7349932319226916639[135] = 0;
   out_7349932319226916639[136] = 0;
   out_7349932319226916639[137] = 0;
   out_7349932319226916639[138] = 0;
   out_7349932319226916639[139] = 0;
   out_7349932319226916639[140] = 0;
   out_7349932319226916639[141] = 0;
   out_7349932319226916639[142] = 0;
   out_7349932319226916639[143] = 0;
   out_7349932319226916639[144] = 0;
   out_7349932319226916639[145] = 0;
   out_7349932319226916639[146] = 0;
   out_7349932319226916639[147] = 0;
   out_7349932319226916639[148] = 0;
   out_7349932319226916639[149] = 0;
   out_7349932319226916639[150] = 0;
   out_7349932319226916639[151] = 0;
   out_7349932319226916639[152] = 1;
   out_7349932319226916639[153] = 0;
   out_7349932319226916639[154] = 0;
   out_7349932319226916639[155] = 0;
   out_7349932319226916639[156] = 0;
   out_7349932319226916639[157] = 0;
   out_7349932319226916639[158] = 0;
   out_7349932319226916639[159] = 0;
   out_7349932319226916639[160] = 0;
   out_7349932319226916639[161] = 0;
   out_7349932319226916639[162] = 0;
   out_7349932319226916639[163] = 0;
   out_7349932319226916639[164] = 0;
   out_7349932319226916639[165] = 0;
   out_7349932319226916639[166] = 0;
   out_7349932319226916639[167] = 0;
   out_7349932319226916639[168] = 0;
   out_7349932319226916639[169] = 0;
   out_7349932319226916639[170] = 0;
   out_7349932319226916639[171] = 1;
   out_7349932319226916639[172] = 0;
   out_7349932319226916639[173] = 0;
   out_7349932319226916639[174] = 0;
   out_7349932319226916639[175] = 0;
   out_7349932319226916639[176] = 0;
   out_7349932319226916639[177] = 0;
   out_7349932319226916639[178] = 0;
   out_7349932319226916639[179] = 0;
   out_7349932319226916639[180] = 0;
   out_7349932319226916639[181] = 0;
   out_7349932319226916639[182] = 0;
   out_7349932319226916639[183] = 0;
   out_7349932319226916639[184] = 0;
   out_7349932319226916639[185] = 0;
   out_7349932319226916639[186] = 0;
   out_7349932319226916639[187] = 0;
   out_7349932319226916639[188] = 0;
   out_7349932319226916639[189] = 0;
   out_7349932319226916639[190] = 1;
   out_7349932319226916639[191] = 0;
   out_7349932319226916639[192] = 0;
   out_7349932319226916639[193] = 0;
   out_7349932319226916639[194] = 0;
   out_7349932319226916639[195] = 0;
   out_7349932319226916639[196] = 0;
   out_7349932319226916639[197] = 0;
   out_7349932319226916639[198] = 0;
   out_7349932319226916639[199] = 0;
   out_7349932319226916639[200] = 0;
   out_7349932319226916639[201] = 0;
   out_7349932319226916639[202] = 0;
   out_7349932319226916639[203] = 0;
   out_7349932319226916639[204] = 0;
   out_7349932319226916639[205] = 0;
   out_7349932319226916639[206] = 0;
   out_7349932319226916639[207] = 0;
   out_7349932319226916639[208] = 0;
   out_7349932319226916639[209] = 1;
   out_7349932319226916639[210] = 0;
   out_7349932319226916639[211] = 0;
   out_7349932319226916639[212] = 0;
   out_7349932319226916639[213] = 0;
   out_7349932319226916639[214] = 0;
   out_7349932319226916639[215] = 0;
   out_7349932319226916639[216] = 0;
   out_7349932319226916639[217] = 0;
   out_7349932319226916639[218] = 0;
   out_7349932319226916639[219] = 0;
   out_7349932319226916639[220] = 0;
   out_7349932319226916639[221] = 0;
   out_7349932319226916639[222] = 0;
   out_7349932319226916639[223] = 0;
   out_7349932319226916639[224] = 0;
   out_7349932319226916639[225] = 0;
   out_7349932319226916639[226] = 0;
   out_7349932319226916639[227] = 0;
   out_7349932319226916639[228] = 1;
   out_7349932319226916639[229] = 0;
   out_7349932319226916639[230] = 0;
   out_7349932319226916639[231] = 0;
   out_7349932319226916639[232] = 0;
   out_7349932319226916639[233] = 0;
   out_7349932319226916639[234] = 0;
   out_7349932319226916639[235] = 0;
   out_7349932319226916639[236] = 0;
   out_7349932319226916639[237] = 0;
   out_7349932319226916639[238] = 0;
   out_7349932319226916639[239] = 0;
   out_7349932319226916639[240] = 0;
   out_7349932319226916639[241] = 0;
   out_7349932319226916639[242] = 0;
   out_7349932319226916639[243] = 0;
   out_7349932319226916639[244] = 0;
   out_7349932319226916639[245] = 0;
   out_7349932319226916639[246] = 0;
   out_7349932319226916639[247] = 1;
   out_7349932319226916639[248] = 0;
   out_7349932319226916639[249] = 0;
   out_7349932319226916639[250] = 0;
   out_7349932319226916639[251] = 0;
   out_7349932319226916639[252] = 0;
   out_7349932319226916639[253] = 0;
   out_7349932319226916639[254] = 0;
   out_7349932319226916639[255] = 0;
   out_7349932319226916639[256] = 0;
   out_7349932319226916639[257] = 0;
   out_7349932319226916639[258] = 0;
   out_7349932319226916639[259] = 0;
   out_7349932319226916639[260] = 0;
   out_7349932319226916639[261] = 0;
   out_7349932319226916639[262] = 0;
   out_7349932319226916639[263] = 0;
   out_7349932319226916639[264] = 0;
   out_7349932319226916639[265] = 0;
   out_7349932319226916639[266] = 1;
   out_7349932319226916639[267] = 0;
   out_7349932319226916639[268] = 0;
   out_7349932319226916639[269] = 0;
   out_7349932319226916639[270] = 0;
   out_7349932319226916639[271] = 0;
   out_7349932319226916639[272] = 0;
   out_7349932319226916639[273] = 0;
   out_7349932319226916639[274] = 0;
   out_7349932319226916639[275] = 0;
   out_7349932319226916639[276] = 0;
   out_7349932319226916639[277] = 0;
   out_7349932319226916639[278] = 0;
   out_7349932319226916639[279] = 0;
   out_7349932319226916639[280] = 0;
   out_7349932319226916639[281] = 0;
   out_7349932319226916639[282] = 0;
   out_7349932319226916639[283] = 0;
   out_7349932319226916639[284] = 0;
   out_7349932319226916639[285] = 1;
   out_7349932319226916639[286] = 0;
   out_7349932319226916639[287] = 0;
   out_7349932319226916639[288] = 0;
   out_7349932319226916639[289] = 0;
   out_7349932319226916639[290] = 0;
   out_7349932319226916639[291] = 0;
   out_7349932319226916639[292] = 0;
   out_7349932319226916639[293] = 0;
   out_7349932319226916639[294] = 0;
   out_7349932319226916639[295] = 0;
   out_7349932319226916639[296] = 0;
   out_7349932319226916639[297] = 0;
   out_7349932319226916639[298] = 0;
   out_7349932319226916639[299] = 0;
   out_7349932319226916639[300] = 0;
   out_7349932319226916639[301] = 0;
   out_7349932319226916639[302] = 0;
   out_7349932319226916639[303] = 0;
   out_7349932319226916639[304] = 1;
   out_7349932319226916639[305] = 0;
   out_7349932319226916639[306] = 0;
   out_7349932319226916639[307] = 0;
   out_7349932319226916639[308] = 0;
   out_7349932319226916639[309] = 0;
   out_7349932319226916639[310] = 0;
   out_7349932319226916639[311] = 0;
   out_7349932319226916639[312] = 0;
   out_7349932319226916639[313] = 0;
   out_7349932319226916639[314] = 0;
   out_7349932319226916639[315] = 0;
   out_7349932319226916639[316] = 0;
   out_7349932319226916639[317] = 0;
   out_7349932319226916639[318] = 0;
   out_7349932319226916639[319] = 0;
   out_7349932319226916639[320] = 0;
   out_7349932319226916639[321] = 0;
   out_7349932319226916639[322] = 0;
   out_7349932319226916639[323] = 1;
}
void h_4(double *state, double *unused, double *out_4584591657819233036) {
   out_4584591657819233036[0] = state[6] + state[9];
   out_4584591657819233036[1] = state[7] + state[10];
   out_4584591657819233036[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_1019931527634906188) {
   out_1019931527634906188[0] = 0;
   out_1019931527634906188[1] = 0;
   out_1019931527634906188[2] = 0;
   out_1019931527634906188[3] = 0;
   out_1019931527634906188[4] = 0;
   out_1019931527634906188[5] = 0;
   out_1019931527634906188[6] = 1;
   out_1019931527634906188[7] = 0;
   out_1019931527634906188[8] = 0;
   out_1019931527634906188[9] = 1;
   out_1019931527634906188[10] = 0;
   out_1019931527634906188[11] = 0;
   out_1019931527634906188[12] = 0;
   out_1019931527634906188[13] = 0;
   out_1019931527634906188[14] = 0;
   out_1019931527634906188[15] = 0;
   out_1019931527634906188[16] = 0;
   out_1019931527634906188[17] = 0;
   out_1019931527634906188[18] = 0;
   out_1019931527634906188[19] = 0;
   out_1019931527634906188[20] = 0;
   out_1019931527634906188[21] = 0;
   out_1019931527634906188[22] = 0;
   out_1019931527634906188[23] = 0;
   out_1019931527634906188[24] = 0;
   out_1019931527634906188[25] = 1;
   out_1019931527634906188[26] = 0;
   out_1019931527634906188[27] = 0;
   out_1019931527634906188[28] = 1;
   out_1019931527634906188[29] = 0;
   out_1019931527634906188[30] = 0;
   out_1019931527634906188[31] = 0;
   out_1019931527634906188[32] = 0;
   out_1019931527634906188[33] = 0;
   out_1019931527634906188[34] = 0;
   out_1019931527634906188[35] = 0;
   out_1019931527634906188[36] = 0;
   out_1019931527634906188[37] = 0;
   out_1019931527634906188[38] = 0;
   out_1019931527634906188[39] = 0;
   out_1019931527634906188[40] = 0;
   out_1019931527634906188[41] = 0;
   out_1019931527634906188[42] = 0;
   out_1019931527634906188[43] = 0;
   out_1019931527634906188[44] = 1;
   out_1019931527634906188[45] = 0;
   out_1019931527634906188[46] = 0;
   out_1019931527634906188[47] = 1;
   out_1019931527634906188[48] = 0;
   out_1019931527634906188[49] = 0;
   out_1019931527634906188[50] = 0;
   out_1019931527634906188[51] = 0;
   out_1019931527634906188[52] = 0;
   out_1019931527634906188[53] = 0;
}
void h_10(double *state, double *unused, double *out_1380053579547500222) {
   out_1380053579547500222[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_1380053579547500222[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_1380053579547500222[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_3709435454553678736) {
   out_3709435454553678736[0] = 0;
   out_3709435454553678736[1] = 9.8100000000000005*cos(state[1]);
   out_3709435454553678736[2] = 0;
   out_3709435454553678736[3] = 0;
   out_3709435454553678736[4] = -state[8];
   out_3709435454553678736[5] = state[7];
   out_3709435454553678736[6] = 0;
   out_3709435454553678736[7] = state[5];
   out_3709435454553678736[8] = -state[4];
   out_3709435454553678736[9] = 0;
   out_3709435454553678736[10] = 0;
   out_3709435454553678736[11] = 0;
   out_3709435454553678736[12] = 1;
   out_3709435454553678736[13] = 0;
   out_3709435454553678736[14] = 0;
   out_3709435454553678736[15] = 1;
   out_3709435454553678736[16] = 0;
   out_3709435454553678736[17] = 0;
   out_3709435454553678736[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_3709435454553678736[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_3709435454553678736[20] = 0;
   out_3709435454553678736[21] = state[8];
   out_3709435454553678736[22] = 0;
   out_3709435454553678736[23] = -state[6];
   out_3709435454553678736[24] = -state[5];
   out_3709435454553678736[25] = 0;
   out_3709435454553678736[26] = state[3];
   out_3709435454553678736[27] = 0;
   out_3709435454553678736[28] = 0;
   out_3709435454553678736[29] = 0;
   out_3709435454553678736[30] = 0;
   out_3709435454553678736[31] = 1;
   out_3709435454553678736[32] = 0;
   out_3709435454553678736[33] = 0;
   out_3709435454553678736[34] = 1;
   out_3709435454553678736[35] = 0;
   out_3709435454553678736[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_3709435454553678736[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_3709435454553678736[38] = 0;
   out_3709435454553678736[39] = -state[7];
   out_3709435454553678736[40] = state[6];
   out_3709435454553678736[41] = 0;
   out_3709435454553678736[42] = state[4];
   out_3709435454553678736[43] = -state[3];
   out_3709435454553678736[44] = 0;
   out_3709435454553678736[45] = 0;
   out_3709435454553678736[46] = 0;
   out_3709435454553678736[47] = 0;
   out_3709435454553678736[48] = 0;
   out_3709435454553678736[49] = 0;
   out_3709435454553678736[50] = 1;
   out_3709435454553678736[51] = 0;
   out_3709435454553678736[52] = 0;
   out_3709435454553678736[53] = 1;
}
void h_13(double *state, double *unused, double *out_4566442779732991046) {
   out_4566442779732991046[0] = state[3];
   out_4566442779732991046[1] = state[4];
   out_4566442779732991046[2] = state[5];
}
void H_13(double *state, double *unused, double *out_4232205352967238989) {
   out_4232205352967238989[0] = 0;
   out_4232205352967238989[1] = 0;
   out_4232205352967238989[2] = 0;
   out_4232205352967238989[3] = 1;
   out_4232205352967238989[4] = 0;
   out_4232205352967238989[5] = 0;
   out_4232205352967238989[6] = 0;
   out_4232205352967238989[7] = 0;
   out_4232205352967238989[8] = 0;
   out_4232205352967238989[9] = 0;
   out_4232205352967238989[10] = 0;
   out_4232205352967238989[11] = 0;
   out_4232205352967238989[12] = 0;
   out_4232205352967238989[13] = 0;
   out_4232205352967238989[14] = 0;
   out_4232205352967238989[15] = 0;
   out_4232205352967238989[16] = 0;
   out_4232205352967238989[17] = 0;
   out_4232205352967238989[18] = 0;
   out_4232205352967238989[19] = 0;
   out_4232205352967238989[20] = 0;
   out_4232205352967238989[21] = 0;
   out_4232205352967238989[22] = 1;
   out_4232205352967238989[23] = 0;
   out_4232205352967238989[24] = 0;
   out_4232205352967238989[25] = 0;
   out_4232205352967238989[26] = 0;
   out_4232205352967238989[27] = 0;
   out_4232205352967238989[28] = 0;
   out_4232205352967238989[29] = 0;
   out_4232205352967238989[30] = 0;
   out_4232205352967238989[31] = 0;
   out_4232205352967238989[32] = 0;
   out_4232205352967238989[33] = 0;
   out_4232205352967238989[34] = 0;
   out_4232205352967238989[35] = 0;
   out_4232205352967238989[36] = 0;
   out_4232205352967238989[37] = 0;
   out_4232205352967238989[38] = 0;
   out_4232205352967238989[39] = 0;
   out_4232205352967238989[40] = 0;
   out_4232205352967238989[41] = 1;
   out_4232205352967238989[42] = 0;
   out_4232205352967238989[43] = 0;
   out_4232205352967238989[44] = 0;
   out_4232205352967238989[45] = 0;
   out_4232205352967238989[46] = 0;
   out_4232205352967238989[47] = 0;
   out_4232205352967238989[48] = 0;
   out_4232205352967238989[49] = 0;
   out_4232205352967238989[50] = 0;
   out_4232205352967238989[51] = 0;
   out_4232205352967238989[52] = 0;
   out_4232205352967238989[53] = 0;
}
void h_14(double *state, double *unused, double *out_645314204552090307) {
   out_645314204552090307[0] = state[6];
   out_645314204552090307[1] = state[7];
   out_645314204552090307[2] = state[8];
}
void H_14(double *state, double *unused, double *out_4983172383974390717) {
   out_4983172383974390717[0] = 0;
   out_4983172383974390717[1] = 0;
   out_4983172383974390717[2] = 0;
   out_4983172383974390717[3] = 0;
   out_4983172383974390717[4] = 0;
   out_4983172383974390717[5] = 0;
   out_4983172383974390717[6] = 1;
   out_4983172383974390717[7] = 0;
   out_4983172383974390717[8] = 0;
   out_4983172383974390717[9] = 0;
   out_4983172383974390717[10] = 0;
   out_4983172383974390717[11] = 0;
   out_4983172383974390717[12] = 0;
   out_4983172383974390717[13] = 0;
   out_4983172383974390717[14] = 0;
   out_4983172383974390717[15] = 0;
   out_4983172383974390717[16] = 0;
   out_4983172383974390717[17] = 0;
   out_4983172383974390717[18] = 0;
   out_4983172383974390717[19] = 0;
   out_4983172383974390717[20] = 0;
   out_4983172383974390717[21] = 0;
   out_4983172383974390717[22] = 0;
   out_4983172383974390717[23] = 0;
   out_4983172383974390717[24] = 0;
   out_4983172383974390717[25] = 1;
   out_4983172383974390717[26] = 0;
   out_4983172383974390717[27] = 0;
   out_4983172383974390717[28] = 0;
   out_4983172383974390717[29] = 0;
   out_4983172383974390717[30] = 0;
   out_4983172383974390717[31] = 0;
   out_4983172383974390717[32] = 0;
   out_4983172383974390717[33] = 0;
   out_4983172383974390717[34] = 0;
   out_4983172383974390717[35] = 0;
   out_4983172383974390717[36] = 0;
   out_4983172383974390717[37] = 0;
   out_4983172383974390717[38] = 0;
   out_4983172383974390717[39] = 0;
   out_4983172383974390717[40] = 0;
   out_4983172383974390717[41] = 0;
   out_4983172383974390717[42] = 0;
   out_4983172383974390717[43] = 0;
   out_4983172383974390717[44] = 1;
   out_4983172383974390717[45] = 0;
   out_4983172383974390717[46] = 0;
   out_4983172383974390717[47] = 0;
   out_4983172383974390717[48] = 0;
   out_4983172383974390717[49] = 0;
   out_4983172383974390717[50] = 0;
   out_4983172383974390717[51] = 0;
   out_4983172383974390717[52] = 0;
   out_4983172383974390717[53] = 0;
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

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_8103268452349598751) {
  err_fun(nom_x, delta_x, out_8103268452349598751);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6690850611443897520) {
  inv_err_fun(nom_x, true_x, out_6690850611443897520);
}
void pose_H_mod_fun(double *state, double *out_4171848068364657623) {
  H_mod_fun(state, out_4171848068364657623);
}
void pose_f_fun(double *state, double dt, double *out_585638171426643664) {
  f_fun(state,  dt, out_585638171426643664);
}
void pose_F_fun(double *state, double dt, double *out_7349932319226916639) {
  F_fun(state,  dt, out_7349932319226916639);
}
void pose_h_4(double *state, double *unused, double *out_4584591657819233036) {
  h_4(state, unused, out_4584591657819233036);
}
void pose_H_4(double *state, double *unused, double *out_1019931527634906188) {
  H_4(state, unused, out_1019931527634906188);
}
void pose_h_10(double *state, double *unused, double *out_1380053579547500222) {
  h_10(state, unused, out_1380053579547500222);
}
void pose_H_10(double *state, double *unused, double *out_3709435454553678736) {
  H_10(state, unused, out_3709435454553678736);
}
void pose_h_13(double *state, double *unused, double *out_4566442779732991046) {
  h_13(state, unused, out_4566442779732991046);
}
void pose_H_13(double *state, double *unused, double *out_4232205352967238989) {
  H_13(state, unused, out_4232205352967238989);
}
void pose_h_14(double *state, double *unused, double *out_645314204552090307) {
  h_14(state, unused, out_645314204552090307);
}
void pose_H_14(double *state, double *unused, double *out_4983172383974390717) {
  H_14(state, unused, out_4983172383974390717);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
