#ifndef __PERFORMANCE_IMPOVE_H__
#define __PERFORMANCE_IMPOVE_H__

#include "AGlobalVariables.h"
#include "pid_reg.h"

/* ---------------------------------------------------------------------------
 * Case 1 / 7 / 8 performance options.
 *
 * Every option is OFF by default. When an option is off the corresponding
 * function is a strict pass-through of the original code path, so the
 * baseline behaviour is unchanged and each item can be compared A/B.
 *
 * All switches and tuning values are plain global variables: they can be
 * changed from the CCS watch window while the target is running.
 *
 * The C sources of this project are GBK encoded. Keep this file ASCII only.
 * ------------------------------------------------------------------------- */

/* master switches, 0 = original code path */
extern int PERF_EN_POS_FDB;    /* case 8 position loop uses 10 kHz encoder angle */
extern int PERF_EN_SPD_OBS;    /* 10 kHz speed observer instead of M*Data.Speed */
extern int PERF_EN_SPD_GAIN;   /* smooth speed loop gain scheduling             */
extern int PERF_EN_ESO;        /* speed loop disturbance observer feedforward  */
extern int PERF_EN_PIX;        /* frame held pixel + spike gate (case 1/7)     */
extern int PERF_EN_FR_NORM;    /* normalise case 1/7 gain by frame period      */
extern int PERF_EN_C7_HOLD;    /* case 7 holds position when pixel invalid     */
extern int PERF_EN_C7_DB;      /* case 7 centre deadband + offset limit        */
extern int PERF_EN_TRK_AB;     /* case 8 innovation gate + adaptive beta       */
extern int PERF_EN_TRK_REF;    /* case 8 reference slew limit / soft landing   */
extern int PERF_EN_TRK_AB_M1;  /* case 8, M1 only: gate + beta drop            */
extern int PERF_EN_TRK_REF_M1; /* case 8, M1 only: reference slew limit        */
extern int PERF_EN_DEBUG;      /* update the debug snapshot                    */

/* bit n enables an option for case n; default = case 1, 7 and 8 */
extern int PERF_MASK_M1;
extern int PERF_MASK_M2;

/* tuning values, see Performance_Impove.c for the meaning */
extern float PERF_ISR_DT;           /* s, servo ISR period                    */
extern float PERF_SPD_OBS_K;        /* first order LPF coefficient, 0..1      */
extern float PERF_SPD_OBS_DTH_MAX;  /* deg per ISR, sanity clamp              */
extern float PERF_SPD_GAIN_LO;      /* Kp multiplier near zero error          */
extern float PERF_SPD_GAIN_HI;      /* Kp multiplier far from zero error      */
extern float PERF_SPD_GAIN_DB;      /* deg, transition half width             */
extern float PERF_ESO_WO;           /* rad/s observer bandwidth               */
extern float PERF_ESO_B0;           /* V -> rad/s^2, identify before enabling */
extern float PERF_ESO_MAX;          /* V, feedforward clamp                   */
extern float PERF_ESO_UMAX;         /* V, output clamp                        */
extern float PERF_PIX_RES_MAX;      /* px, two point prediction residual gate */
extern float PERF_FR_NOM;           /* s, nominal frame period                */
extern float PERF_FR_MIN;           /* gain factor clamp, low side            */
extern float PERF_FR_MAX;           /* gain factor clamp, high side           */
extern float PERF_C7_OFF_MAX;       /* deg, max pixel offset command          */
extern float PERF_C7_DB_PIX;        /* px, centre deadband                    */
extern float PERF_TRK_EGATE;        /* deg, innovation clamp, M2 path         */
extern float PERF_TRK_BETA_MAX;     /* M2 path: beta boost at the gate        */
extern float PERF_TRK_VMAX;         /* deg/s, reference slew limit, M2 path   */
extern float PERF_TRK_EGATE_M1;     /* deg, M1 innovation clamp               */
extern float PERF_TRK_BETA_LO;      /* M1 path: beta multiplier over the gate */
extern float PERF_TRK_VMAX_M1;      /* deg/s, M1 reference slew limit         */

typedef struct {
    /* frame tracking for the case 1/7 pixel conditioning */
    int   frame_cnt;
    int   frame_valid;
    int   frame_new;
    float frame_age;
    float tf_meas;
    float pix_out;
    float pix_p1;
    float pix_p2;
    int   pix_init;
    int   pix_reject;
    int   pix_lost;

    /* 10 kHz speed observer */
    int   spd_mode;
    float spd_th_pre;
    float spd_raw;
    float spd_f;
    float spd_out;
    float spd_used;

    /* smooth speed loop gain scheduling */
    float gain_mult;

    /* linear extended state observer */
    float eso_z1;
    float eso_z2;
    float eso_uff;

    /* case 7 reference */
    float c7_ref;

    /* case 8 alpha-beta and reference shaping */
    float ab_err;
    float ab_beta;
    int   ab_gate_cnt;
    float ref_prev;
} Perf_Axis_Reg;

extern Perf_Axis_Reg Perf_M1;
extern Perf_Axis_Reg Perf_M2;

typedef struct {
    float m1_spd_raw;
    float m1_spd_f;
    float m1_spd_out;
    float m2_spd_raw;
    float m2_spd_f;
    float m2_spd_out;
    float m1_eso_z1;
    float m1_eso_z2;
    float m1_eso_uff;
    float m2_eso_z1;
    float m2_eso_z2;
    float m2_eso_uff;
    float m1_pix_out;
    float m1_pix_reject;
    float m2_pix_out;
    float m2_pix_reject;
    float m1_tf;
    float m2_tf;
    float m1_fr_norm;
    float m2_fr_norm;
    float m1_gain_mult;
    float m2_gain_mult;
    float m1_ab_err;
    float m1_ab_beta;
    float m2_ab_err;
    float m2_ab_beta;
    float m1_ref_step;
    float m2_ref_step;
    int   m1_mode;
    int   m2_mode;
} Perf_Dbg_Reg;

extern Perf_Dbg_Reg Perf_Dbg;

void Perf_Init(void);

void Perf_Trk_Reset_M1(void);
void Perf_Trk_Reset_M2(void);

float Perf_Pos_Fdb_M1(float fdb);
float Perf_Pos_Fdb_M2(float fdb);

float Perf_Spd_Fdb_M1(float spd);
float Perf_Spd_Fdb_M2(float spd);

void Perf_Spd_Gain_M1(PIDREG *pid);
void Perf_Spd_Gain_M2(PIDREG *pid);

float Perf_ESO_M1(float u);
float Perf_ESO_M2(float u);

int Perf_Pix_M1(int pix);
int Perf_Pix_M2(int pix);

float Perf_FR_Norm_M1(void);
float Perf_FR_Norm_M2(void);

float Perf_Case7_Ref_M1(float ref, float fdb);
float Perf_Case7_Ref_M2(float ref, float fdb);

void Perf_Trk_AB_M1(Track_Reg *t, float err);
void Perf_Trk_AB_M2(Track_Reg *t, float err);

void Perf_Trk_Ref_M1(void);
void Perf_Trk_Ref_M2(void);

#endif
