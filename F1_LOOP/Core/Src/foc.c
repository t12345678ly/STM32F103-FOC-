//
// Created by 26875 on 2025/12/31.
// 定点 FOC + SVPWM（TI IQmath, Q24）
//

#include "foc.h"
#include "../../iqmath/include/IQmathLib.h"

// ======================================================
// 全局 Q 格式
// ======================================================
#define GLOBAL_Q 24

// ======================================================
// IQ 常量
// ======================================================
#define IQ_HALF        _IQ(0.5)
#define IQ_ONE         _IQ(1.0)
#define IQ_TWO         _IQ(2.0)

#define IQ_SQRT3       _IQ(1.7320508075688772)
#define IQ_INV_SQRT3   _IQ(0.5773502691896258)
#define IQ_2_DIV_3     _IQ(0.6666666666666666)

#define IQ_HALF        _IQ(0.5f)
#define IQ_ONE         _IQ(1.0f)
#define IQ_ZERO        _IQ(0.0f)
#define IQ_SQRT3_2     _IQ(0.86602540378f)   // sqrt(3)/2

// 直流母线电压（在 foc.h 中定义 VDC）
#define VDC_IQ         _IQ(VDC)

// ======================================================
// 变量定义（定点）
// ======================================================
_iq u_d = 0;
_iq u_q = 0;
_iq theta = 0;

_iq u_alpha = 0;
_iq u_beta  = 0;

_iq u_a = 0;
_iq u_b = 0;
_iq u_c = 0;

_iq t_a = 0;
_iq t_b = 0;
_iq t_c = 0;

// ======================================================
// Clarke 变换（abc → αβ）
// ======================================================
void clarke(void)
{
    u_alpha = u_a;
    u_beta  = _IQmpy((u_a + _IQmpy(IQ_TWO, u_b)), IQ_INV_SQRT3);
}

// ======================================================
// Clarke 逆变换（αβ → abc）
// ======================================================
void iclarke(void)
{
    // 修正：使用标准Clarke逆变换公式
    // u_a = u_alpha
    // u_b = -0.5*u_alpha + (√3/2)*u_beta
    // u_c = -0.5*u_alpha - (√3/2)*u_beta

    u_a = u_alpha;
    u_b = _IQmpy(_IQ(-0.5), u_alpha) + _IQmpy(_IQ(0.86602540378), u_beta);
    u_c = _IQmpy(_IQ(-0.5), u_alpha) - _IQmpy(_IQ(0.86602540378), u_beta);
}

// ======================================================
// Park 变换（αβ → dq）
// ======================================================
void park(void)
{
    _iq cos_theta = _IQcos(theta);
    _iq sin_theta = _IQsin(theta);

    u_d = _IQmpy(u_alpha, cos_theta) + _IQmpy(u_beta, sin_theta);
    u_q = _IQmpy(u_beta, cos_theta) - _IQmpy(u_alpha, sin_theta);
}

// ======================================================
// 逆 Park 变换（dq → αβ）
// ======================================================
void ipark(void)
{
    _iq cos_theta = _IQcos(theta);
    _iq sin_theta = _IQsin(theta);

    u_alpha = _IQmpy(u_d, cos_theta) - _IQmpy(u_q, sin_theta);
    u_beta  = _IQmpy(u_d, sin_theta) + _IQmpy(u_q, cos_theta);
}


void svpwm()
{
    /* ---------- 1. 幅值限制 |U| <= Vdc/sqrt(3) ---------- */
    _iq u_alpha_iq = u_alpha;
    _iq u_beta_iq  = u_beta;

    // |U| ≈ sqrt(uα² + uβ²)
    _iq u_ref = _IQsqrt(
                    _IQmpy(u_alpha_iq, u_alpha_iq) +
                    _IQmpy(u_beta_iq , u_beta_iq)
                );

    _iq u_max = _IQmpy(VDC_IQ, IQ_INV_SQRT3);

    if (u_ref > u_max)
    {
        _iq scale = _IQdiv(u_max, u_ref);
        u_alpha_iq = _IQmpy(u_alpha_iq, scale);
        u_beta_iq  = _IQmpy(u_beta_iq , scale);
    }

    /* ---------- 2. 反 Clarke，三相电压 ---------- */
    _iq Ua = u_alpha_iq;

    _iq Ub = -_IQmpy(_IQ(0.5f), u_alpha_iq)
             + _IQmpy(IQ_SQRT3_2, u_beta_iq);

    _iq Uc = -_IQmpy(_IQ(0.5f), u_alpha_iq)
             - _IQmpy(IQ_SQRT3_2, u_beta_iq);

    /* ---------- 3. 求最大最小 ---------- */
    _iq Umax = Ua;
    if (Ub > Umax) Umax = Ub;
    if (Uc > Umax) Umax = Uc;

    _iq Umin = Ua;
    if (Ub < Umin) Umin = Ub;
    if (Uc < Umin) Umin = Uc;

    /* ---------- 4. 中心化 ---------- */
    _iq U0 = _IQmpy(_IQ(0.5f), (Umax + Umin));

    Ua = _IQdiv((Ua - U0), VDC_IQ) + IQ_HALF;
    Ub = _IQdiv((Ub - U0), VDC_IQ) + IQ_HALF;
    Uc = _IQdiv((Uc - U0), VDC_IQ) + IQ_HALF;

    /* ---------- 5. 限幅 [0,1] ---------- */
    if (Ua > IQ_ONE) Ua = IQ_ONE;
    if (Ua < IQ_ZERO) Ua = IQ_ZERO;

    if (Ub > IQ_ONE) Ub = IQ_ONE;
    if (Ub < IQ_ZERO) Ub = IQ_ZERO;

    if (Uc > IQ_ONE) Uc = IQ_ONE;
    if (Uc < IQ_ZERO) Uc = IQ_ZERO;

    /* ---------- 6. 输出占空比 ---------- */
    t_a = Ua;
    t_b = Ub;
    t_c = Uc;
}
