/* ===========================================================================
 * Performance_Impove.c
 *
 * Optional improvements for case 1 / 7 / 8. All logic lives in this file.
 * Existing modules only call the small wrapper functions below, so every
 * item can be enabled or disabled independently at run time from the CCS
 * watch window (PERF_EN_xxx = 0 / 1).
 *
 * When a switch is 0 the wrapper reproduces the original behaviour exactly:
 *   - Perf_Pos_Fdb_*   returns the caller supplied feedback
 *   - Perf_Spd_Fdb_*   returns M*Data.Speed
 *   - Perf_Pix_*       returns the raw pixel
 *   - Perf_FR_Norm_*   returns 1.0
 *   - Perf_Case7_Ref_* returns the original reference
 *   - Perf_Trk_AB_*    executes the original two alpha-beta lines
 *   - Perf_Trk_Ref_*   only keeps the limiter state in sync
 *
 * The project sources are GBK encoded, keep this file ASCII only.
 * ========================================================================= */

#include "Performance_Impove.h"
#include <math.h>

#define PERF_RAD2DEG 57.29578f

/* ------------------------------------------------------------------------- */
/* switches                                                                   */
/* ------------------------------------------------------------------------- */
int PERF_EN_POS_FDB  = 0;
int PERF_EN_SPD_OBS  = 0;
int PERF_EN_SPD_GAIN = 0;
int PERF_EN_ESO      = 0;
int PERF_EN_PIX      = 0;
int PERF_EN_FR_NORM  = 0;
int PERF_EN_C7_HOLD  = 0;
int PERF_EN_C7_DB    = 0;
int PERF_EN_TRK_AB   = 0;
int PERF_EN_TRK_REF  = 0;
int PERF_EN_DEBUG    = 1;

/* case 8, M1 axis only. M2 keeps using PERF_EN_TRK_AB / PERF_EN_TRK_REF, so
 * the validated M2 behaviour is not touched by these two switches. */
int PERF_EN_TRK_AB_M1  = 1;
int PERF_EN_TRK_REF_M1 = 1;

/* bit n = enable for case n; default case 1, 7, 8 */
int PERF_MASK_M1 = (1 << 1) | (1 << 7) | (1 << 8);
int PERF_MASK_M2 = (1 << 1) | (1 << 7) | (1 << 8);

/* ------------------------------------------------------------------------- */
/* tuning values                                                              */
/* ------------------------------------------------------------------------- */
float PERF_ISR_DT          = 0.0001f;   /* 10 kHz servo ISR               */
float PERF_SPD_OBS_K       = 0.08f;     /* approx 130 Hz first order LPF  */
float PERF_SPD_OBS_DTH_MAX = 0.2f;      /* deg per ISR, about 2000 deg/s  */
float PERF_SPD_GAIN_LO     = 1.0f;      /* multiplier at zero error       */
float PERF_SPD_GAIN_HI     = 1.7f;      /* multiplier at full error       */
float PERF_SPD_GAIN_DB     = 0.25f;     /* deg, transition half width     */
float PERF_ESO_WO          = 300.0f;    /* rad/s                          */
float PERF_ESO_B0          = 0.0f;      /* set after identification       */
float PERF_ESO_MAX         = 0.3f;      /* V                              */
float PERF_ESO_UMAX        = 1.0f;      /* V                              */
float PERF_PIX_RES_MAX     = 15.0f;     /* px, prediction residual gate   */
float PERF_FR_NOM          = 0.0125f;   /* s, 80 Hz nominal               */
float PERF_FR_MIN          = 0.5f;
float PERF_FR_MAX          = 2.0f;
float PERF_C7_OFF_MAX      = 1.0f;      /* deg                            */
float PERF_C7_DB_PIX       = 0.75f;     /* px                             */
float PERF_TRK_EGATE       = 0.5f;      /* deg, M2 path                   */
float PERF_TRK_BETA_MAX    = 2.0f;      /* M2 path only, kept unchanged   */
float PERF_TRK_VMAX        = 200.0f;    /* deg/s, M2 path                 */

/* case 8, M1 path only. Kept separate so the M2 tuning values above stay
 * exactly as validated on the rig. */
float PERF_TRK_EGATE_M1    = 0.35f;     /* deg, about 15 px               */
float PERF_TRK_BETA_LO     = 0.25f;     /* beta multiplier over the gate  */
float PERF_TRK_VMAX_M1     = 30.0f;     /* deg/s, reference slew          */

/* ------------------------------------------------------------------------- */
/* state                                                                      */
/* ------------------------------------------------------------------------- */
Perf_Axis_Reg Perf_M1;
Perf_Axis_Reg Perf_M2;
Perf_Dbg_Reg  Perf_Dbg;

/* ------------------------------------------------------------------------- */
/* small helpers                                                              */
/* ------------------------------------------------------------------------- */
static int perf_hit(int mask, int mode)
{
    if (mode < 0)  return 0;
    if (mode > 30) return 0;
    return (mask >> mode) & 1;
}

static float perf_abs(float x)
{
    if (x < 0.0f) return -x;
    return x;
}

static float perf_clamp(float x, float lo, float hi)
{
    if (x > hi) return hi;
    if (x < lo) return lo;
    return x;
}

static int perf_pix_valid_m1(int pix)
{
    if (pix < (int)TRK_PIX_MIN) return 0;
    if (pix > (int)TRK_PIX_MAX) return 0;
    return 1;
}

static int perf_pix_valid_m2(int pix)
{
    if (pix < (int)TRK_PIX_MIN) return 0;
    if (pix > (int)TRK_PIX_MAX) return 0;
    return 1;
}

/* Frame period measurement for the case 1 / 7 helpers. Called by Perf_Pix_*
 * on every ISR; Perf_FR_Norm_* must be called after it in the same ISR. */
static void perf_frame_update_m1(void)
{
    int   cnt;
    float tf;

    cnt = Data1_C2TC1_R[2];

    if (cnt != Perf_M1.frame_cnt)
    {
        tf = Perf_M1.frame_age;
        if (tf < TRK_TF_MIN) tf = TRK_TF_MIN;
        if (tf > TRK_TF_MAX) tf = TRK_TF_MAX;

        if (Perf_M1.frame_valid)
        {
            Perf_M1.tf_meas += 0.2f * (tf - Perf_M1.tf_meas);
        }
        else
        {
            Perf_M1.tf_meas    = tf;
            Perf_M1.frame_valid = 1;
        }

        Perf_M1.frame_cnt = cnt;
        Perf_M1.frame_age = 0.0f;
        Perf_M1.frame_new = 1;
    }
    else
    {
        if (Perf_M1.frame_age < 1.0f) Perf_M1.frame_age += PERF_ISR_DT;
        Perf_M1.frame_new = 0;
    }

    if (PERF_EN_DEBUG) Perf_Dbg.m1_tf = Perf_M1.tf_meas;
}

static void perf_frame_update_m2(void)
{
    int   cnt;
    float tf;

    cnt = Data1_C2TC1_R[2];

    if (cnt != Perf_M2.frame_cnt)
    {
        tf = Perf_M2.frame_age;
        if (tf < TRK_TF_MIN) tf = TRK_TF_MIN;
        if (tf > TRK_TF_MAX) tf = TRK_TF_MAX;

        if (Perf_M2.frame_valid)
        {
            Perf_M2.tf_meas += 0.2f * (tf - Perf_M2.tf_meas);
        }
        else
        {
            Perf_M2.tf_meas    = tf;
            Perf_M2.frame_valid = 1;
        }

        Perf_M2.frame_cnt = cnt;
        Perf_M2.frame_age = 0.0f;
        Perf_M2.frame_new = 1;
    }
    else
    {
        if (Perf_M2.frame_age < 1.0f) Perf_M2.frame_age += PERF_ISR_DT;
        Perf_M2.frame_new = 0;
    }

    if (PERF_EN_DEBUG) Perf_Dbg.m2_tf = Perf_M2.tf_meas;
}

/* ------------------------------------------------------------------------- */
/* init / reset                                                               */
/* ------------------------------------------------------------------------- */
void Perf_Init(void)
{
    Perf_M1.frame_cnt   = Data1_C2TC1_R[2];
    Perf_M1.frame_valid = 0;
    Perf_M1.frame_new   = 0;
    Perf_M1.frame_age   = 0.0f;
    Perf_M1.tf_meas     = TRK_TF_NOM;
    Perf_M1.pix_out     = 0.0f;
    Perf_M1.pix_p1      = 0.0f;
    Perf_M1.pix_p2      = 0.0f;
    Perf_M1.pix_init    = 0;
    Perf_M1.pix_reject  = 0;
    Perf_M1.pix_lost    = 0;
    Perf_M1.spd_mode    = -1;
    Perf_M1.spd_th_pre  = M1Data.Pos_MechTheta;
    Perf_M1.spd_raw     = 0.0f;
    Perf_M1.spd_f       = 0.0f;
    Perf_M1.spd_out     = 0.0f;
    Perf_M1.spd_used    = 0.0f;
    Perf_M1.gain_mult   = 1.0f;
    Perf_M1.eso_z1      = 0.0f;
    Perf_M1.eso_z2      = 0.0f;
    Perf_M1.eso_uff     = 0.0f;
    Perf_M1.c7_ref      = 0.0f;
    Perf_M1.ab_err      = 0.0f;
    Perf_M1.ab_beta     = TRK_BETA;
    Perf_M1.ab_gate_cnt = 0;
    Perf_M1.ref_prev    = M1Data.Pos_MechTheta;

    Perf_M2.frame_cnt   = Data1_C2TC1_R[2];
    Perf_M2.frame_valid = 0;
    Perf_M2.frame_new   = 0;
    Perf_M2.frame_age   = 0.0f;
    Perf_M2.tf_meas     = TRK_TF_NOM;
    Perf_M2.pix_out     = 0.0f;
    Perf_M2.pix_p1      = 0.0f;
    Perf_M2.pix_p2      = 0.0f;
    Perf_M2.pix_init    = 0;
    Perf_M2.pix_reject  = 0;
    Perf_M2.pix_lost    = 0;
    Perf_M2.spd_mode    = -1;
    Perf_M2.spd_th_pre  = M2Data.Pos_MechTheta;
    Perf_M2.spd_raw     = 0.0f;
    Perf_M2.spd_f       = 0.0f;
    Perf_M2.spd_out     = 0.0f;
    Perf_M2.spd_used    = 0.0f;
    Perf_M2.gain_mult   = 1.0f;
    Perf_M2.eso_z1      = 0.0f;
    Perf_M2.eso_z2      = 0.0f;
    Perf_M2.eso_uff     = 0.0f;
    Perf_M2.c7_ref      = 0.0f;
    Perf_M2.ab_err      = 0.0f;
    Perf_M2.ab_beta     = TRK_BETA;
    Perf_M2.ab_gate_cnt = 0;
    Perf_M2.ref_prev    = M2Data.Pos_MechTheta;

    Perf_Dbg.m1_mode = -1;
    Perf_Dbg.m2_mode = -1;
}

void Perf_Trk_Reset_M1(void)
{
    Perf_M1.ref_prev    = M1Data.Pos_MechTheta;
    Perf_M1.ab_err      = 0.0f;
    Perf_M1.ab_beta     = TRK_BETA;
    Perf_M1.ab_gate_cnt = 0;
}

void Perf_Trk_Reset_M2(void)
{
    Perf_M2.ref_prev    = M2Data.Pos_MechTheta;
    Perf_M2.ab_err      = 0.0f;
    Perf_M2.ab_beta     = TRK_BETA;
    Perf_M2.ab_gate_cnt = 0;
}

/* ------------------------------------------------------------------------- */
/* position feedback                                                          */
/*                                                                            */
/* Only used for case 8. In case 7 the reference is built from the previous   */
/* 500 Hz feedback value, so replacing only the feedback would subtract the   */
/* 100 us motion from the pixel error and change the loop gain. Case 8 builds */
/* its reference from the current encoder angle, so both are consistent.      */
/* ------------------------------------------------------------------------- */
float Perf_Pos_Fdb_M1(float fdb)
{
    if (!PERF_EN_POS_FDB)      return fdb;
    if (Motors_Loop.Motor1 != 8) return fdb;
    return M1Data.Pos_MechTheta;
}

float Perf_Pos_Fdb_M2(float fdb)
{
    if (!PERF_EN_POS_FDB)      return fdb;
    if (Motors_Loop.Motor2 != 8) return fdb;
    return M2Data.Pos_MechTheta;
}

/* ------------------------------------------------------------------------- */
/* 10 kHz speed observer                                                      */
/*                                                                            */
/* The original speed is updated at 1 kHz and low pass filtered at 50 Hz /    */
/* 100 Hz, which adds about 5 ms of delay in the 10 kHz speed loop. This      */
/* observer differentiates the 24 bit encoder every 100 us and applies a      */
/* light first order filter, about 1 ms of delay.                             */
/* ------------------------------------------------------------------------- */
float Perf_Spd_Fdb_M1(float spd)
{
    float dth, raw, y;

    if (Perf_M1.spd_mode != Motors_Loop.Motor1)
    {
        Perf_M1.spd_mode   = Motors_Loop.Motor1;
        Perf_M1.spd_th_pre = M1Data.Pos_MechTheta;
        Perf_M1.spd_raw    = 0.0f;
        Perf_M1.spd_f      = 0.0f;
        Perf_M1.spd_out    = 0.0f;
        Perf_M1.spd_used   = spd;
        Perf_M1.eso_z1     = 0.0f;
        Perf_M1.eso_z2     = 0.0f;
        Perf_M1.eso_uff    = 0.0f;
        if (PERF_EN_DEBUG) Perf_Dbg.m1_mode = Motors_Loop.Motor1;
        return spd;
    }

    dth = M1Data.Pos_MechTheta - Perf_M1.spd_th_pre;
    if (dth >  180.0f) dth -= 360.0f;
    if (dth < -180.0f) dth += 360.0f;
    Perf_M1.spd_th_pre = M1Data.Pos_MechTheta;

    /* a gap after start up, a mode change or a bad sample */
    if ((dth > PERF_SPD_OBS_DTH_MAX) || (dth < -PERF_SPD_OBS_DTH_MAX))
    {
        Perf_M1.spd_raw  = 0.0f;
        Perf_M1.spd_f    = 0.0f;
        Perf_M1.spd_out  = 0.0f;
        Perf_M1.spd_used = spd;
        return spd;
    }

    raw = dth / PERF_ISR_DT;                       /* deg/s */
    y   = Perf_M1.spd_f + PERF_SPD_OBS_K * (raw - Perf_M1.spd_f);
    Perf_M1.spd_f   = y;
    Perf_M1.spd_raw = raw;
    Perf_M1.spd_out = y / PERF_RAD2DEG;            /* rad/s */

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m1_spd_raw = raw;
        Perf_Dbg.m1_spd_f   = y;
        Perf_Dbg.m1_spd_out = Perf_M1.spd_out;
    }

    if (PERF_EN_SPD_OBS && perf_hit(PERF_MASK_M1, Motors_Loop.Motor1))
    {
        Perf_M1.spd_used = Perf_M1.spd_out;
        return Perf_M1.spd_out;
    }

    Perf_M1.spd_used = spd;
    return spd;
}

float Perf_Spd_Fdb_M2(float spd)
{
    float dth, raw, y;

    if (Perf_M2.spd_mode != Motors_Loop.Motor2)
    {
        Perf_M2.spd_mode   = Motors_Loop.Motor2;
        Perf_M2.spd_th_pre = M2Data.Pos_MechTheta;
        Perf_M2.spd_raw    = 0.0f;
        Perf_M2.spd_f      = 0.0f;
        Perf_M2.spd_out    = 0.0f;
        Perf_M2.spd_used   = spd;
        Perf_M2.eso_z1     = 0.0f;
        Perf_M2.eso_z2     = 0.0f;
        Perf_M2.eso_uff    = 0.0f;
        if (PERF_EN_DEBUG) Perf_Dbg.m2_mode = Motors_Loop.Motor2;
        return spd;
    }

    dth = M2Data.Pos_MechTheta - Perf_M2.spd_th_pre;
    if (dth >  180.0f) dth -= 360.0f;
    if (dth < -180.0f) dth += 360.0f;
    Perf_M2.spd_th_pre = M2Data.Pos_MechTheta;

    if ((dth > PERF_SPD_OBS_DTH_MAX) || (dth < -PERF_SPD_OBS_DTH_MAX))
    {
        Perf_M2.spd_raw  = 0.0f;
        Perf_M2.spd_f    = 0.0f;
        Perf_M2.spd_out  = 0.0f;
        Perf_M2.spd_used = spd;
        return spd;
    }

    raw = dth / PERF_ISR_DT;
    y   = Perf_M2.spd_f + PERF_SPD_OBS_K * (raw - Perf_M2.spd_f);
    Perf_M2.spd_f   = y;
    Perf_M2.spd_raw = raw;
    Perf_M2.spd_out = y / PERF_RAD2DEG;

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m2_spd_raw = raw;
        Perf_Dbg.m2_spd_f   = y;
        Perf_Dbg.m2_spd_out = Perf_M2.spd_out;
    }

    if (PERF_EN_SPD_OBS && perf_hit(PERF_MASK_M2, Motors_Loop.Motor2))
    {
        Perf_M2.spd_used = Perf_M2.spd_out;
        return Perf_M2.spd_out;
    }

    Perf_M2.spd_used = spd;
    return spd;
}

/* ------------------------------------------------------------------------- */
/* smooth speed loop gain scheduling                                          */
/*                                                                            */
/* The original code switches Kp / Ki in hard pixel bands. The image window   */
/* dependent thresholds and the steps are avoided here: the multiplier is a    */
/* smooth function of the angle error in degrees.                             */
/* ------------------------------------------------------------------------- */
void Perf_Spd_Gain_M1(PIDREG *pid)
{
    float e, s, mult;
    int   mode;

    if (!PERF_EN_SPD_GAIN) return;

    mode = Motors_Loop.Motor1;
    if (!perf_hit(PERF_MASK_M1, mode)) return;
    if (PERF_SPD_GAIN_DB <= 0.0f) return;

    if (mode == 1)
    {
        /* M1_PID_Pic.Err * K1_M1 is the pixel error, convert to degrees */
        e = perf_abs(M1_PID_Pic.Err * K1_M1) * PERF_RAD2DEG / TRK_FX;
    }
    else if ((mode == 4) || (mode == 5) || (mode == 7) || (mode == 8))
    {
        e = perf_abs(M1_PID_Pos.Err);
    }
    else
    {
        return;
    }

    s = e / PERF_SPD_GAIN_DB;
    if (s > 1.0f) s = 1.0f;
    s = s * s * (3.0f - 2.0f * s);                 /* smoothstep */
    mult = PERF_SPD_GAIN_LO + (PERF_SPD_GAIN_HI - PERF_SPD_GAIN_LO) * s;

    Perf_M1.gain_mult = mult;
    if (PERF_EN_DEBUG) Perf_Dbg.m1_gain_mult = mult;

    pid->Kp = M1Param.PID_Spd.Kp * 0.01f * mult;
    pid->Ki = M1Param.PID_Spd.Ki * 0.0001f * mult;
}

void Perf_Spd_Gain_M2(PIDREG *pid)
{
    float e, s, mult;
    int   mode;

    if (!PERF_EN_SPD_GAIN) return;

    mode = Motors_Loop.Motor2;
    if (!perf_hit(PERF_MASK_M2, mode)) return;
    if (PERF_SPD_GAIN_DB <= 0.0f) return;

    if (mode == 1)
    {
        e = perf_abs(M2_PID_Pic.Err * K1_M2) * PERF_RAD2DEG / TRK_FY;
    }
    else if ((mode == 4) || (mode == 5) || (mode == 7) || (mode == 8))
    {
        e = perf_abs(M2_PID_Pos.Err);
    }
    else
    {
        return;
    }

    s = e / PERF_SPD_GAIN_DB;
    if (s > 1.0f) s = 1.0f;
    s = s * s * (3.0f - 2.0f * s);
    mult = PERF_SPD_GAIN_LO + (PERF_SPD_GAIN_HI - PERF_SPD_GAIN_LO) * s;

    Perf_M2.gain_mult = mult;
    if (PERF_EN_DEBUG) Perf_Dbg.m2_gain_mult = mult;

    pid->Kp = M2Param.PID_Spd.Kp * 0.01f * mult;
    pid->Ki = M2Param.PID_Spd.Ki * 0.0001f * mult;
}

/* ------------------------------------------------------------------------- */
/* linear extended state observer on the speed loop                           */
/*                                                                            */
/* Model: dw/dt = b0 * u + d, z1 estimates the speed and z2 the lumped        */
/* disturbance. The compensation is u_ff = -z2 / b0. PERF_ESO_B0 must be      */
/* identified from a small speed step before this is enabled; while it is 0   */
/* the function returns u unchanged.                                          */
/* ------------------------------------------------------------------------- */
float Perf_ESO_M1(float u)
{
    float e, z1, z2, uff, out;

    if (PERF_ESO_B0 == 0.0f) return u;

    e  = Perf_M1.eso_z1 - Perf_M1.spd_used;
    z1 = Perf_M1.eso_z1 + (PERF_ESO_B0 * u + Perf_M1.eso_z2
                           - PERF_ESO_WO * e) * PERF_ISR_DT;
    z2 = Perf_M1.eso_z2 + (-PERF_ESO_WO * PERF_ESO_WO * e) * PERF_ISR_DT;

    Perf_M1.eso_z1 = z1;
    Perf_M1.eso_z2 = z2;

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m1_eso_z1 = z1;
        Perf_Dbg.m1_eso_z2 = z2;
    }

    if (!PERF_EN_ESO) return u;
    if (!perf_hit(PERF_MASK_M1, Motors_Loop.Motor1)) return u;

    uff = -z2 / PERF_ESO_B0;
    uff = perf_clamp(uff, -PERF_ESO_MAX, PERF_ESO_MAX);
    Perf_M1.eso_uff = uff;
    if (PERF_EN_DEBUG) Perf_Dbg.m1_eso_uff = uff;

    out = u + uff;
    return perf_clamp(out, -PERF_ESO_UMAX, PERF_ESO_UMAX);
}

float Perf_ESO_M2(float u)
{
    float e, z1, z2, uff, out;

    if (PERF_ESO_B0 == 0.0f) return u;

    e  = Perf_M2.eso_z1 - Perf_M2.spd_used;
    z1 = Perf_M2.eso_z1 + (PERF_ESO_B0 * u + Perf_M2.eso_z2
                           - PERF_ESO_WO * e) * PERF_ISR_DT;
    z2 = Perf_M2.eso_z2 + (-PERF_ESO_WO * PERF_ESO_WO * e) * PERF_ISR_DT;

    Perf_M2.eso_z1 = z1;
    Perf_M2.eso_z2 = z2;

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m2_eso_z1 = z1;
        Perf_Dbg.m2_eso_z2 = z2;
    }

    if (!PERF_EN_ESO) return u;
    if (!perf_hit(PERF_MASK_M2, Motors_Loop.Motor2)) return u;

    uff = -z2 / PERF_ESO_B0;
    uff = perf_clamp(uff, -PERF_ESO_MAX, PERF_ESO_MAX);
    Perf_M2.eso_uff = uff;
    if (PERF_EN_DEBUG) Perf_Dbg.m2_eso_uff = uff;

    out = u + uff;
    return perf_clamp(out, -PERF_ESO_UMAX, PERF_ESO_UMAX);
}

/* ------------------------------------------------------------------------- */
/* pixel conditioning for case 1 / 7                                          */
/*                                                                            */
/* The output is held between frames. A new sample is rejected when it        */
/* deviates from the two point linear prediction by more than the gate; a     */
/* second consecutive deviation is accepted as a real step. Invalid pixels    */
/* are passed through so the existing validity logic still sees them.         */
/* ------------------------------------------------------------------------- */
int Perf_Pix_M1(int pix)
{
    float pred, res;

    perf_frame_update_m1();

    if (!perf_pix_valid_m1(pix))
    {
        if (Perf_M1.frame_new)
        {
            if (Perf_M1.pix_lost < 30000) Perf_M1.pix_lost++;
            if (Perf_M1.pix_lost > 3) Perf_M1.pix_init = 0;
        }
        if (PERF_EN_DEBUG) Perf_Dbg.m1_pix_out = (float)pix;
        return pix;
    }

    Perf_M1.pix_lost = 0;

    if (Perf_M1.frame_new)
    {
        if (!PERF_EN_PIX || (Perf_M1.pix_init == 0))
        {
            Perf_M1.pix_p2     = Perf_M1.pix_p1;
            Perf_M1.pix_p1     = (float)pix;
            Perf_M1.pix_out    = (float)pix;
            Perf_M1.pix_init   = 1;
            Perf_M1.pix_reject = 0;
        }
        else
        {
            pred = 2.0f * Perf_M1.pix_p1 - Perf_M1.pix_p2;
            res  = (float)pix - pred;

            if ((res > PERF_PIX_RES_MAX) || (res < -PERF_PIX_RES_MAX))
            {
                Perf_M1.pix_reject++;
                if (Perf_M1.pix_reject >= 2)
                {
                    /* two consecutive outliers: accept as a real step */
                    Perf_M1.pix_p2     = Perf_M1.pix_p1;
                    Perf_M1.pix_p1     = (float)pix;
                    Perf_M1.pix_out    = (float)pix;
                    Perf_M1.pix_reject = 0;
                }
                else
                {
                    Perf_M1.pix_out = Perf_M1.pix_p1;
                }
            }
            else
            {
                Perf_M1.pix_p2     = Perf_M1.pix_p1;
                Perf_M1.pix_p1     = (float)pix;
                Perf_M1.pix_out    = (float)pix;
                Perf_M1.pix_reject = 0;
            }
        }
    }

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m1_pix_out    = Perf_M1.pix_out;
        Perf_Dbg.m1_pix_reject = (float)Perf_M1.pix_reject;
    }

    if (!PERF_EN_PIX) return pix;
    return (int)Perf_M1.pix_out;
}

int Perf_Pix_M2(int pix)
{
    float pred, res;

    perf_frame_update_m2();

    if (!perf_pix_valid_m2(pix))
    {
        if (Perf_M2.frame_new)
        {
            if (Perf_M2.pix_lost < 30000) Perf_M2.pix_lost++;
            if (Perf_M2.pix_lost > 3) Perf_M2.pix_init = 0;
        }
        if (PERF_EN_DEBUG) Perf_Dbg.m2_pix_out = (float)pix;
        return pix;
    }

    Perf_M2.pix_lost = 0;

    if (Perf_M2.frame_new)
    {
        if (!PERF_EN_PIX || (Perf_M2.pix_init == 0))
        {
            Perf_M2.pix_p2     = Perf_M2.pix_p1;
            Perf_M2.pix_p1     = (float)pix;
            Perf_M2.pix_out    = (float)pix;
            Perf_M2.pix_init   = 1;
            Perf_M2.pix_reject = 0;
        }
        else
        {
            pred = 2.0f * Perf_M2.pix_p1 - Perf_M2.pix_p2;
            res  = (float)pix - pred;

            if ((res > PERF_PIX_RES_MAX) || (res < -PERF_PIX_RES_MAX))
            {
                Perf_M2.pix_reject++;
                if (Perf_M2.pix_reject >= 2)
                {
                    Perf_M2.pix_p2     = Perf_M2.pix_p1;
                    Perf_M2.pix_p1     = (float)pix;
                    Perf_M2.pix_out    = (float)pix;
                    Perf_M2.pix_reject = 0;
                }
                else
                {
                    Perf_M2.pix_out = Perf_M2.pix_p1;
                }
            }
            else
            {
                Perf_M2.pix_p2     = Perf_M2.pix_p1;
                Perf_M2.pix_p1     = (float)pix;
                Perf_M2.pix_out    = (float)pix;
                Perf_M2.pix_reject = 0;
            }
        }
    }

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m2_pix_out    = Perf_M2.pix_out;
        Perf_Dbg.m2_pix_reject = (float)Perf_M2.pix_reject;
    }

    if (!PERF_EN_PIX) return pix;
    return (int)Perf_M2.pix_out;
}

/* ------------------------------------------------------------------------- */
/* frame period normalisation for the case 1 / 7 image loop                   */
/* ------------------------------------------------------------------------- */
float Perf_FR_Norm_M1(void)
{
    float tf, f;

    if (!PERF_EN_FR_NORM) return 1.0f;
    if (!perf_hit(PERF_MASK_M1, Motors_Loop.Motor1)) return 1.0f;

    tf = Perf_M1.tf_meas;
    if (tf < TRK_TF_MIN) tf = TRK_TF_MIN;
    if (tf > TRK_TF_MAX) tf = TRK_TF_MAX;

    f = PERF_FR_NOM / tf;
    f = perf_clamp(f, PERF_FR_MIN, PERF_FR_MAX);

    if (PERF_EN_DEBUG) Perf_Dbg.m1_fr_norm = f;
    return f;
}

float Perf_FR_Norm_M2(void)
{
    float tf, f;

    if (!PERF_EN_FR_NORM) return 1.0f;
    if (!perf_hit(PERF_MASK_M2, Motors_Loop.Motor2)) return 1.0f;

    tf = Perf_M2.tf_meas;
    if (tf < TRK_TF_MIN) tf = TRK_TF_MIN;
    if (tf > TRK_TF_MAX) tf = TRK_TF_MAX;

    f = PERF_FR_NOM / tf;
    f = perf_clamp(f, PERF_FR_MIN, PERF_FR_MAX);

    if (PERF_EN_DEBUG) Perf_Dbg.m2_fr_norm = f;
    return f;
}

/* ------------------------------------------------------------------------- */
/* case 7 reference protection                                                */
/* ------------------------------------------------------------------------- */
float Perf_Case7_Ref_M1(float ref, float fdb)
{
    int   pix;
    float off, f;

    pix = Perf_Pix_M1(Data1_C2TC1_R[0]);

    if ((!PERF_EN_C7_HOLD) && (!PERF_EN_C7_DB) && (!PERF_EN_FR_NORM)
        && (!PERF_EN_PIX))
    {
        return ref;
    }

    if (!perf_pix_valid_m1(pix))
    {
        if (PERF_EN_C7_HOLD)
        {
            Perf_M1.c7_ref = fdb;
            return fdb;
        }
        return ref;
    }

    if (PERF_EN_PIX && (pix != Data1_C2TC1_R[0]))
    {
        /* the gate is holding an older pixel, rebuild the angle offset.
           Same sign as case 8: TRK_M1_SGN = -1 -> (pix - TRK_CX). */
        off = 57.29578f * atan(((float)(pix - TRK_CX)) / TRK_FX);
    }
    else
    {
        off = ref - fdb;
    }

    if (PERF_EN_FR_NORM)
    {
        f   = Perf_FR_Norm_M1();
        off = off * f;
    }

    if (PERF_EN_C7_DB)
    {
        if (perf_abs((float)pix - (float)TRK_CX) <= PERF_C7_DB_PIX)
        {
            off = 0.0f;
        }
        off = perf_clamp(off, -PERF_C7_OFF_MAX, PERF_C7_OFF_MAX);
    }

    Perf_M1.c7_ref = fdb + off;
    return Perf_M1.c7_ref;
}

float Perf_Case7_Ref_M2(float ref, float fdb)
{
    int   pix;
    float off, f;

    pix = Perf_Pix_M2(Data1_C2TC1_R[1]);

    if ((!PERF_EN_C7_HOLD) && (!PERF_EN_C7_DB) && (!PERF_EN_FR_NORM)
        && (!PERF_EN_PIX))
    {
        return ref;
    }

    if (!perf_pix_valid_m2(pix))
    {
        if (PERF_EN_C7_HOLD)
        {
            Perf_M2.c7_ref = fdb;
            return fdb;
        }
        return ref;
    }

    if (PERF_EN_PIX && (pix != Data1_C2TC1_R[1]))
    {
        /* the gate is holding an older pixel, rebuild the angle offset */
        off = 57.29578f * atan(((float)(pix - TRK_CY)) / TRK_FY);
    }
    else
    {
        off = ref - fdb;
    }

    if (PERF_EN_FR_NORM)
    {
        f   = Perf_FR_Norm_M2();
        off = off * f;
    }

    if (PERF_EN_C7_DB)
    {
        if (perf_abs((float)pix - (float)TRK_CY) <= PERF_C7_DB_PIX)
        {
            off = 0.0f;
        }
        off = perf_clamp(off, -PERF_C7_OFF_MAX, PERF_C7_OFF_MAX);
    }

    Perf_M2.c7_ref = fdb + off;
    return Perf_M2.c7_ref;
}

/* ------------------------------------------------------------------------- */
/* case 8 alpha-beta update                                                   */
/* ------------------------------------------------------------------------- */
void Perf_Trk_AB_M1(Track_Reg *t, float err)
{
    float err_c, beta;

    if (!PERF_EN_TRK_AB_M1)
    {
        t->th_hat += t->w_hat * t->tf_meas + TRK_ALPHA * err;
        t->w_hat  += TRK_BETA * err / t->tf_meas;
        return;
    }

    /* Innovation gate. A large innovation is not target motion: it comes from
     * a target jump, a misdetection or the gimbal's own motion inside the
     * image latency (the pixel is captured one latency earlier than the
     * encoder angle that is added to it). Integrating that into w_hat is what
     * made the rate run away during acquisition and drove M1 out of the
     * 128x128 window.
     *
     * Only the rate update is gated. theta_hat keeps the full innovation so a
     * real target step is still corrected at the normal alpha per frame; the
     * reference slew limiter (Perf_Trk_Ref_M1) already keeps such a step away
     * from the motor. */
    err_c = err;
    if (PERF_TRK_EGATE_M1 > 0.0f)
    {
        err_c = perf_clamp(err_c, -PERF_TRK_EGATE_M1, PERF_TRK_EGATE_M1);
    }

    beta = TRK_BETA;
    if ((PERF_TRK_EGATE_M1 > 0.0f)
        && ((err > PERF_TRK_EGATE_M1) || (err < -PERF_TRK_EGATE_M1)))
    {
        beta = TRK_BETA * PERF_TRK_BETA_LO;
        Perf_M1.ab_gate_cnt++;
    }

    t->th_hat += t->w_hat * t->tf_meas + TRK_ALPHA * err;
    t->w_hat  += beta * err_c / t->tf_meas;

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m1_ab_err  = err;
        Perf_Dbg.m1_ab_beta = beta;
    }
}

void Perf_Trk_AB_M2(Track_Reg *t, float err)
{
    float err_c, beta, r;

    if (!PERF_EN_TRK_AB)
    {
        t->th_hat += t->w_hat * t->tf_meas + TRK_ALPHA * err;
        t->w_hat  += TRK_BETA * err / t->tf_meas;
        return;
    }

    err_c = err;
    if (PERF_TRK_EGATE > 0.0f)
    {
        err_c = perf_clamp(err_c, -PERF_TRK_EGATE, PERF_TRK_EGATE);
    }

    beta = TRK_BETA;
    if (PERF_TRK_EGATE > 0.0f)
    {
        r = perf_abs(err) / PERF_TRK_EGATE;
        if (r > 1.0f) r = 1.0f;
        beta = TRK_BETA * (1.0f + (PERF_TRK_BETA_MAX - 1.0f) * r * r);
    }

    t->th_hat += t->w_hat * t->tf_meas + TRK_ALPHA * err_c;
    t->w_hat  += beta * err_c / t->tf_meas;

    if (PERF_EN_DEBUG)
    {
        Perf_Dbg.m2_ab_err  = err;
        Perf_Dbg.m2_ab_beta = beta;
    }
    if (err != err_c) Perf_M2.ab_gate_cnt++;
}

/* ------------------------------------------------------------------------- */
/* case 8 reference shaping                                                   */
/*                                                                            */
/* Limits the per ISR change of pos_ref. Normal tracking (tens of deg/s) is   */
/* far below the limit, only acquisition and dropout edges are softened.      */
/* ------------------------------------------------------------------------- */
void Perf_Trk_Ref_M1(void)
{
    float d, lim;

    if ((!PERF_EN_TRK_REF_M1) || (PERF_TRK_VMAX_M1 <= 0.0f))
    {
        Perf_M1.ref_prev = M1_Track.pos_ref;
        if (PERF_EN_DEBUG) Perf_Dbg.m1_ref_step = 0.0f;
        return;
    }

    lim = PERF_TRK_VMAX_M1 * PERF_ISR_DT;

    if (M1_Track.init == 0)
    {
        /* soft landing: ramp towards the current encoder angle */
        d = M1Data.Pos_MechTheta - Perf_M1.ref_prev;
    }
    else
    {
        d = M1_Track.pos_ref - Perf_M1.ref_prev;
    }

    d = perf_clamp(d, -lim, lim);
    Perf_M1.ref_prev += d;
    M1_Track.pos_ref  = Perf_M1.ref_prev;

    if (PERF_EN_DEBUG) Perf_Dbg.m1_ref_step = d;
}

void Perf_Trk_Ref_M2(void)
{
    float d, lim;

    if ((!PERF_EN_TRK_REF) || (PERF_TRK_VMAX <= 0.0f))
    {
        Perf_M2.ref_prev = M2_Track.pos_ref;
        if (PERF_EN_DEBUG) Perf_Dbg.m2_ref_step = 0.0f;
        return;
    }

    lim = PERF_TRK_VMAX * PERF_ISR_DT;

    if (M2_Track.init == 0)
    {
        d = M2Data.Pos_MechTheta - Perf_M2.ref_prev;
    }
    else
    {
        d = M2_Track.pos_ref - Perf_M2.ref_prev;
    }

    d = perf_clamp(d, -lim, lim);
    Perf_M2.ref_prev += d;
    M2_Track.pos_ref  = Perf_M2.ref_prev;

    if (PERF_EN_DEBUG) Perf_Dbg.m2_ref_step = d;
}

/* end of file */
