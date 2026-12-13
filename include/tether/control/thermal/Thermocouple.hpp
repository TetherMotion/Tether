/**
 * @file Thermocouple.hpp
 * @brief ITS-90 thermocouple linearization — NIST Monograph 175 /
 *        SRD 60 reference functions for types B, E, J, K, N, R, S, T.
 *
 * @details
 * Forward (`thermocoupleEmfMv`) evaluates the piecewise reference
 * polynomial E(t90) in mV with the reference junction at 0 °C; type K
 * additionally carries the Gaussian correction term of the 0–1372 °C
 * range. Inverse (`thermocoupleTempC`) evaluates the NIST inverse
 * polynomial t90(E) over the published mV sub-ranges.
 *
 * Cold-junction compensation follows the standard two-junction
 * relation E_meas = E(T_hot) - E(T_cold): the function adds the
 * forward emf of `coldJunctionC` to the measured emf before applying
 * the inverse polynomial, so a terminal/reference junction measured
 * by a second channel can be compensated exactly (not by a linear
 * Seebeck approximation).
 *
 * Out-of-range inputs return quiet NaN — callers must check
 * `std::isnan` before using the result. All functions are `noexcept`,
 * allocation-free and deterministic, suitable for cyclic tasks.
 *
 * The `ThermocoupleType` enumerator values intentionally match the
 * `Type` selector used by the TetherPLC `Atc_TempCtrl` ST library
 * (`F_AtcTcEMF`/`F_AtcTcTemp`/`FB_AtcTcIn`): B=0, E=1, J=2, K=3,
 * N=4, R=5, S=6, T=7.
 */

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace tether::control::thermal {

/**@brief Thermocouple type — ITS-90 letter designations B,E,J,K,N,R,S,T. */
enum class ThermocoupleType : int {
    B = 0, /**< 70Pt-30Rh vs 94Pt-6Rh, 0..1820 °C */
    E = 1, /**< 90Ni-10Cr vs 55Cu-45Ni (Constantan), -270..1000 °C */
    J = 2, /**< Fe vs 55Cu-45Ni (Constantan), -210..1200 °C */
    K = 3, /**< 90Ni-10Cr vs 95Ni-4Si (Nicrosil-Nisil), -270..1372 °C */
    N = 4, /**< 84Ni-14Cr-2Si vs 95Ni-4Si, -270..1300 °C */
    R = 5, /**< 87Pt-13Rh vs Pt, -50..1768.1 °C */
    S = 6, /**< 90Pt-10Rh vs Pt, -50..1768.1 °C */
    T = 7, /**< Cu vs 55Cu-45Ni (Constantan), -270..400 °C */
};

namespace detail {

inline double tcBad() noexcept {
    return std::numeric_limits<double>::quiet_NaN();
}

/// Horner evaluation of a polynomial with ascending coefficients
/// (c[0] + c[1]*x + ... + c[n-1]*x^(n-1)).
template <std::size_t N>
inline double tcPoly(const std::array<double, N>& c, double x) noexcept {
    double v = c[N - 1];
    for (std::size_t i = N - 1; i > 0; --i) {
        v = v * x + c[i - 1];
    }
    return v;
}

/// Simultaneous Horner evaluation of p(x) and p'(x) for ascending
/// coefficients. The p accumulation order is identical to tcPoly, so
/// the value is bit-identical; dp is the analytic derivative.
template <std::size_t N>
inline void tcPolyAndDeriv(const std::array<double, N>& c, double x,
                           double& p, double& dp) noexcept {
    double v = c[N - 1];
    double d = 0.0;
    for (std::size_t i = N - 1; i > 0; --i) {
        d = d * x + v;
        v = v * x + c[i - 1];
    }
    p = v;
    dp = d;
}

// ---- ITS-90 reference (forward, °C -> mV) coefficient tables -------
// NIST Monograph 175 / SRD 60; piecewise ranges selected below.

// Type B
inline constexpr std::array<double, 7> kTcB_f1 = {
    0.0, -0.00024650818346, 5.9040421171e-06, -1.3257931636e-09,
    1.5668291901e-12, -1.694452924e-15, 6.2990347094e-19,
};
inline constexpr std::array<double, 9> kTcB_f2 = {
    -3.8938168621, 0.02857174747, -8.4885104785e-05, 1.5785280164e-07,
    -1.6835344864e-10, 1.1109794013e-13, -4.4515431033e-17, 9.8975640821e-21,
    -9.3791330289e-25,
};

// Type E
inline constexpr std::array<double, 14> kTcE_f1 = {
    0.0, 0.058665508708, 4.5410977124e-05, -7.7998048686e-07,
    -2.5800160843e-08, -5.9452583057e-10, -9.3214058667e-12, -1.0287605534e-13,
    -8.0370123621e-16, -4.3979497391e-18, -1.6414776355e-20, -3.9673619516e-23,
    -5.5827328721e-26, -3.4657842013e-29,
};
inline constexpr std::array<double, 11> kTcE_f2 = {
    0.0, 0.05866550871, 4.5032275582e-05, 2.8908407212e-08,
    -3.3056896652e-10, 6.502440327e-13, -1.9197495504e-16, -1.2536600497e-18,
    2.1489217569e-21, -1.4388041782e-24, 3.5960899481e-28,
};

// Type J
inline constexpr std::array<double, 9> kTcJ_f1 = {
    0.0, 0.050381187815, 3.047583693e-05, -8.568106572e-08,
    1.3228195295e-10, -1.7052958337e-13, 2.0948090697e-16, -1.2538395336e-19,
    1.5631725697e-23,
};
inline constexpr std::array<double, 6> kTcJ_f2 = {
    296.45625681, -1.4976127786, 0.0031787103924, -3.1847686701e-06,
    1.5720819004e-09, -3.0691369056e-13,
};

// Type K (plus the Gaussian correction of the 0..1372 °C range)
inline constexpr std::array<double, 11> kTcK_f1 = {
    0.0, 0.039450128025, 2.3622373598e-05, -3.2858906784e-07,
    -4.9904828777e-09, -6.7509059173e-11, -5.7410327428e-13, -3.1088872894e-15,
    -1.0451609365e-17, -1.9889266878e-20, -1.6322697486e-23,
};
inline constexpr std::array<double, 10> kTcK_f2 = {
    -0.017600413686, 0.038921204975, 1.8558770032e-05, -9.9457592874e-08,
    3.1840945719e-10, -5.6072844889e-13, 5.6075059059e-16, -3.2020720003e-19,
    9.7151147152e-23, -1.2104721275e-26,
};
/// Type K Gaussian term: a0*exp(a1*(t-a2)^2) for the 0..1372 °C range.
inline constexpr std::array<double, 3> kTcK_exp = {
    0.1185976, -0.0001183432, 126.9686,
};

// Type N
inline constexpr std::array<double, 9> kTcN_f1 = {
    0.0, 0.026159105962, 1.0957484228e-05, -9.3841111554e-08,
    -4.6412039759e-11, -2.6303357716e-12, -2.2653438003e-14, -7.6089300791e-17,
    -9.3419667835e-20,
};
inline constexpr std::array<double, 11> kTcN_f2 = {
    0.0, 0.025929394601, 1.571014188e-05, 4.3825627237e-08,
    -2.5261169794e-10, 6.4311819339e-13, -1.0063471519e-15, 9.9745338992e-19,
    -6.0863245607e-22, 2.0849229339e-25, -3.0682196151e-29,
};

// Type R
inline constexpr std::array<double, 10> kTcR_f1 = {
    0.0, 0.00528961729765, 1.39166589782e-05, -2.38855693017e-08,
    3.56916001063e-11, -4.62347666298e-14, 5.00777441034e-17, -3.73105886191e-20,
    1.57716482367e-23, -2.81038625251e-27,
};
inline constexpr std::array<double, 6> kTcR_f2 = {
    2.95157925316, -0.00252061251332, 1.59564501865e-05, -7.64085947576e-09,
    2.05305291024e-12, -2.93359668173e-16,
};
inline constexpr std::array<double, 5> kTcR_f3 = {
    152.232118209, -0.268819888545, 0.000171280280471, -3.45895706453e-08,
    -9.34633971046e-15,
};

// Type S
inline constexpr std::array<double, 9> kTcS_f1 = {
    0.0, 0.00540313308631, 1.2593428974e-05, -2.32477968689e-08,
    3.22028823036e-11, -3.31465196389e-14, 2.55744251786e-17, -1.25068871393e-20,
    2.71443176145e-24,
};
inline constexpr std::array<double, 5> kTcS_f2 = {
    1.32900444085, 0.00334509311344, 6.54805192818e-06, -1.64856259209e-09,
    1.29989605174e-14,
};
inline constexpr std::array<double, 5> kTcS_f3 = {
    146.628232636, -0.258430516752, 0.000163693574641, -3.30439046987e-08,
    -9.43223690612e-15,
};

// Type T
inline constexpr std::array<double, 15> kTcT_f1 = {
    0.0, 0.038748106364, 4.4194434347e-05, 1.1844323105e-07,
    2.0032973554e-08, 9.0138019559e-10, 2.2651156593e-11, 3.6071154205e-13,
    3.8493939883e-15, 2.8213521925e-17, 1.4251594779e-19, 4.8768662286e-22,
    1.079553927e-24, 1.3945027062e-27, 7.9795153927e-31,
};
inline constexpr std::array<double, 9> kTcT_f2 = {
    0.0, 0.038748106364, 3.329222788e-05, 2.0618243404e-07,
    -2.1882256846e-09, 1.0996880928e-11, -3.0815758772e-14, 4.547913529e-17,
    -2.7512901673e-20,
};

// ---- ITS-90 inverse (mV -> °C) coefficient tables -------------------

// Type B
inline constexpr std::array<double, 9> kTcB_i1 = {
    98.423321, 699.715, -847.65304, 1005.2644,
    -833.45952, 455.08542, -155.23037, 29.88675,
    -2.474286,
};
inline constexpr std::array<double, 9> kTcB_i2 = {
    213.15071, 285.10504, -52.742887, 9.9160804,
    -1.2965303, 0.1119587, -0.0060625199, 0.00018661696,
    -2.4878585e-06,
};

// Type E
inline constexpr std::array<double, 10> kTcE_i1 = {
    0.0, 16.977288, -0.4351497, -0.15859697,
    -0.092502871, -0.026084314, -0.0041360199, -0.0003403403,
    -1.156489e-05, 0.0,
};
inline constexpr std::array<double, 10> kTcE_i2 = {
    0.0, 17.057035, -0.23301759, 0.0065435585,
    -7.3562749e-05, -1.7896001e-06, 8.4036165e-08, -1.3735879e-09,
    1.0629823e-11, -3.2447087e-14,
};

// Type J
inline constexpr std::array<double, 9> kTcJ_i1 = {
    0.0, 19.528268, -1.2286185, -1.0752178,
    -0.59086933, -0.17256713, -0.028131513, -0.002396337,
    -8.3823321e-05,
};
inline constexpr std::array<double, 9> kTcJ_i2 = {
    0.0, 19.78425, -0.2001204, 0.01036969,
    -0.0002549687, 3.585153e-06, -5.344285e-08, 5.09989e-10,
    0.0,
};
inline constexpr std::array<double, 9> kTcJ_i3 = {
    -3113.58187, 300.543684, -9.9477323, 0.17027663,
    -0.00143033468, 4.73886084e-06, 0.0, 0.0,
    0.0,
};

// Type K
inline constexpr std::array<double, 10> kTcK_i1 = {
    0.0, 25.173462, -1.1662878, -1.0833638,
    -0.8977354, -0.37342377, -0.086632643, -0.010450598,
    -0.00051920577, 0.0,
};
inline constexpr std::array<double, 10> kTcK_i2 = {
    0.0, 25.08355, 0.07860106, -0.2503131,
    0.0831527, -0.01228034, 0.0009804036, -4.41303e-05,
    1.057734e-06, -1.052755e-08,
};
inline constexpr std::array<double, 10> kTcK_i3 = {
    -131.8058, 48.30222, -1.646031, 0.05464731,
    -0.0009650715, 8.802193e-06, -3.11081e-08, 0.0,
    0.0, 0.0,
};

// Type N
inline constexpr std::array<double, 10> kTcN_i1 = {
    0.0, 38.436847, 1.1010485, 5.2229312,
    7.2060525, 5.8488586, 2.7754916, 0.77075166,
    0.11582665, 0.0073138868,
};
inline constexpr std::array<double, 10> kTcN_i2 = {
    0.0, 38.6896, -1.08267, 0.0470205,
    -2.12169e-06, -0.000117272, 5.3928e-06, -7.98156e-08,
    0.0, 0.0,
};
inline constexpr std::array<double, 10> kTcN_i3 = {
    19.72485, 33.00943, -0.3915159, 0.009855391,
    -0.0001274371, 7.767022e-07, 0.0, 0.0,
    0.0, 0.0,
};

// Type R
inline constexpr std::array<double, 11> kTcR_i1 = {
    0.0, 188.9138, -93.83529, 130.68619,
    -227.0358, 351.45659, -389.539, 282.39471,
    -126.07281, 31.353611, -3.3187769,
};
inline constexpr std::array<double, 11> kTcR_i2 = {
    13.34584505, 147.2644573, -18.44024844, 4.031129726,
    -0.624942836, 0.06468412046, -0.004458750426, 0.0001994710149,
    -5.31340179e-06, 6.481976217e-08, 0.0,
};
inline constexpr std::array<double, 11> kTcR_i3 = {
    -81.99599416, 155.3962042, -8.342197663, 0.4279433549,
    -0.0119157791, 0.0001492290091, 0.0, 0.0,
    0.0, 0.0, 0.0,
};
inline constexpr std::array<double, 11> kTcR_i4 = {
    34061.77836, -7023.729171, 558.2903813, -19.52394635,
    0.2560740231, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
};

// Type S
inline constexpr std::array<double, 10> kTcS_i1 = {
    0.0, 184.94946, -80.0504062, 102.23743,
    -152.248592, 188.821343, -159.085941, 82.302788,
    -23.4181944, 2.7978626,
};
inline constexpr std::array<double, 10> kTcS_i2 = {
    12.91507177, 146.6298863, -15.34713402, 3.145945973,
    -0.4163257839, 0.03187963771, -0.0012916375, 2.183475087e-05,
    -1.447379511e-07, 8.211272125e-09,
};
inline constexpr std::array<double, 10> kTcS_i3 = {
    -80.87801117, 162.1573104, -8.536869453, 0.4719686976,
    -0.01441693666, 0.000208161889, 0.0, 0.0,
    0.0, 0.0,
};
inline constexpr std::array<double, 10> kTcS_i4 = {
    53338.75126, -12358.92298, 1092.657613, -42.65693686,
    0.624720542, 0.0, 0.0, 0.0,
    0.0, 0.0,
};

// Type T
inline constexpr std::array<double, 8> kTcT_i1 = {
    0.0, 25.949192, -0.21316967, 0.79018692,
    0.42527777, 0.13304473, 0.020241446, 0.0012668171,
};
inline constexpr std::array<double, 8> kTcT_i2 = {
    0.0, 25.928, -0.7602961, 0.04637791,
    -0.002165394, 6.048144e-05, -7.293422e-07, 0.0,
};

// ---- per-type forward functions (°C -> mV) -------------------------
// Each tcEmfSeebeck<Type> evaluates E(t) and the Seebeck coefficient
// E'(t) with shared piece selection; tcEmf<Type> keeps the range check
// and delegates, so value and derivative can never disagree on the
// active polynomial piece.

inline void tcEmfSeebeckB(double t, double& e, double& s) noexcept {
    if (t <= 630.615) {
        tcPolyAndDeriv(kTcB_f1, t, e, s);
    } else {
        tcPolyAndDeriv(kTcB_f2, t, e, s);
    }
}
inline double tcEmfB(double t) noexcept {
    if (t < 0.0 || t > 1820.0) return tcBad();
    double e, s;
    tcEmfSeebeckB(t, e, s);
    return e;
}
inline void tcEmfSeebeckE(double t, double& e, double& s) noexcept {
    if (t <= 0.0) {
        tcPolyAndDeriv(kTcE_f1, t, e, s);
    } else {
        tcPolyAndDeriv(kTcE_f2, t, e, s);
    }
}
inline double tcEmfE(double t) noexcept {
    if (t < -270.0 || t > 1000.0) return tcBad();
    double e, s;
    tcEmfSeebeckE(t, e, s);
    return e;
}
inline void tcEmfSeebeckJ(double t, double& e, double& s) noexcept {
    if (t <= 760.0) {
        tcPolyAndDeriv(kTcJ_f1, t, e, s);
    } else {
        tcPolyAndDeriv(kTcJ_f2, t, e, s);
    }
}
inline double tcEmfJ(double t) noexcept {
    if (t < -210.0 || t > 1200.0) return tcBad();
    double e, s;
    tcEmfSeebeckJ(t, e, s);
    return e;
}
inline void tcEmfSeebeckK(double t, double& e, double& s) noexcept {
    if (t <= 0.0) {
        tcPolyAndDeriv(kTcK_f1, t, e, s);
        return;
    }
    tcPolyAndDeriv(kTcK_f2, t, e, s);
    const double d = t - kTcK_exp[2];
    const double g = kTcK_exp[0] * std::exp(kTcK_exp[1] * d * d);
    e += g;
    s += g * 2.0 * kTcK_exp[1] * d;
}
inline double tcEmfK(double t) noexcept {
    if (t < -270.0 || t > 1372.0) return tcBad();
    double e, s;
    tcEmfSeebeckK(t, e, s);
    return e;
}
inline void tcEmfSeebeckN(double t, double& e, double& s) noexcept {
    if (t <= 0.0) {
        tcPolyAndDeriv(kTcN_f1, t, e, s);
    } else {
        tcPolyAndDeriv(kTcN_f2, t, e, s);
    }
}
inline double tcEmfN(double t) noexcept {
    if (t < -270.0 || t > 1300.0) return tcBad();
    double e, s;
    tcEmfSeebeckN(t, e, s);
    return e;
}
inline void tcEmfSeebeckR(double t, double& e, double& s) noexcept {
    if (t <= 1064.18) {
        tcPolyAndDeriv(kTcR_f1, t, e, s);
    } else if (t <= 1664.5) {
        tcPolyAndDeriv(kTcR_f2, t, e, s);
    } else {
        tcPolyAndDeriv(kTcR_f3, t, e, s);
    }
}
inline double tcEmfR(double t) noexcept {
    if (t < -50.0 || t > 1768.1) return tcBad();
    double e, s;
    tcEmfSeebeckR(t, e, s);
    return e;
}
inline void tcEmfSeebeckS(double t, double& e, double& s) noexcept {
    if (t <= 1064.18) {
        tcPolyAndDeriv(kTcS_f1, t, e, s);
    } else if (t <= 1664.5) {
        tcPolyAndDeriv(kTcS_f2, t, e, s);
    } else {
        tcPolyAndDeriv(kTcS_f3, t, e, s);
    }
}
inline double tcEmfS(double t) noexcept {
    if (t < -50.0 || t > 1768.1) return tcBad();
    double e, s;
    tcEmfSeebeckS(t, e, s);
    return e;
}
inline void tcEmfSeebeckT(double t, double& e, double& s) noexcept {
    if (t <= 0.0) {
        tcPolyAndDeriv(kTcT_f1, t, e, s);
    } else {
        tcPolyAndDeriv(kTcT_f2, t, e, s);
    }
}
inline double tcEmfT(double t) noexcept {
    if (t < -270.0 || t > 400.0) return tcBad();
    double e, s;
    tcEmfSeebeckT(t, e, s);
    return e;
}

/// Dispatch E(t) and Seebeck E'(t) by type. No range check — callers
/// must keep t inside the type's defined domain.
inline void tcEmfSeebeck(ThermocoupleType type, double t, double& e,
                         double& s) noexcept {
    switch (type) {
    case ThermocoupleType::B: tcEmfSeebeckB(t, e, s); break;
    case ThermocoupleType::E: tcEmfSeebeckE(t, e, s); break;
    case ThermocoupleType::J: tcEmfSeebeckJ(t, e, s); break;
    case ThermocoupleType::K: tcEmfSeebeckK(t, e, s); break;
    case ThermocoupleType::N: tcEmfSeebeckN(t, e, s); break;
    case ThermocoupleType::R: tcEmfSeebeckR(t, e, s); break;
    case ThermocoupleType::S: tcEmfSeebeckS(t, e, s); break;
    case ThermocoupleType::T: tcEmfSeebeckT(t, e, s); break;
    default: e = tcBad(); s = tcBad(); break;
    }
}

// ---- per-type inverse functions (mV -> °C) --------------------------

inline double tcTempB(double e) noexcept {
    if (e < 0.291 || e > 13.820) return tcBad();
    if (e <= 2.431) return tcPoly(kTcB_i1, e);
    return tcPoly(kTcB_i2, e);
}
inline double tcTempE(double e) noexcept {
    if (e < -8.825 || e > 76.373) return tcBad();
    if (e <= 0.0) return tcPoly(kTcE_i1, e);
    return tcPoly(kTcE_i2, e);
}
inline double tcTempJ(double e) noexcept {
    if (e < -8.095 || e > 69.553) return tcBad();
    if (e <= 0.0) return tcPoly(kTcJ_i1, e);
    if (e <= 42.919) return tcPoly(kTcJ_i2, e);
    return tcPoly(kTcJ_i3, e);
}
inline double tcTempK(double e) noexcept {
    if (e < -5.891 || e > 54.886) return tcBad();
    if (e <= 0.0) return tcPoly(kTcK_i1, e);
    if (e <= 20.644) return tcPoly(kTcK_i2, e);
    return tcPoly(kTcK_i3, e);
}
inline double tcTempN(double e) noexcept {
    if (e < -3.990 || e > 47.513) return tcBad();
    if (e <= 0.0) return tcPoly(kTcN_i1, e);
    if (e <= 20.613) return tcPoly(kTcN_i2, e);
    return tcPoly(kTcN_i3, e);
}
inline double tcTempR(double e) noexcept {
    if (e < -0.226 || e > 21.103) return tcBad();
    if (e <= 1.923) return tcPoly(kTcR_i1, e);
    if (e <= 13.228) return tcPoly(kTcR_i2, e);
    if (e <= 19.739) return tcPoly(kTcR_i3, e);
    return tcPoly(kTcR_i4, e);
}
inline double tcTempS(double e) noexcept {
    if (e < -0.235 || e > 18.693) return tcBad();
    if (e <= 1.874) return tcPoly(kTcS_i1, e);
    if (e <= 11.950) return tcPoly(kTcS_i2, e);
    if (e <= 17.536) return tcPoly(kTcS_i3, e);
    return tcPoly(kTcS_i4, e);
}
inline double tcTempT(double e) noexcept {
    if (e < -5.603 || e > 20.872) return tcBad();
    if (e <= 0.0) return tcPoly(kTcT_i1, e);
    return tcPoly(kTcT_i2, e);
}

} // namespace detail

/**
 * @brief Thermocouple emf in mV for a junction temperature.
 * @param type   ThermocoupleType selector.
 * @param tempC  Measuring-junction temperature, °C (ITS-90 t90).
 * @return EMF in mV referenced to 0 °C, or NaN when `tempC` is outside
 *         the type's defined range (or `type` is invalid).
 */
inline double thermocoupleEmfMv(ThermocoupleType type,
                                double tempC) noexcept {
    switch (type) {
    case ThermocoupleType::B: return detail::tcEmfB(tempC);
    case ThermocoupleType::E: return detail::tcEmfE(tempC);
    case ThermocoupleType::J: return detail::tcEmfJ(tempC);
    case ThermocoupleType::K: return detail::tcEmfK(tempC);
    case ThermocoupleType::N: return detail::tcEmfN(tempC);
    case ThermocoupleType::R: return detail::tcEmfR(tempC);
    case ThermocoupleType::S: return detail::tcEmfS(tempC);
    case ThermocoupleType::T: return detail::tcEmfT(tempC);
    default: return detail::tcBad();
    }
}

/**
 * @brief Thermocouple temperature from measured emf with cold-junction
 *        compensation.
 * @param type            ThermocoupleType selector.
 * @param emfMv           Measured thermoelectric voltage, mV.
 * @param coldJunctionC   Temperature of the reference/cold junction, °C
 *                        (e.g. terminal temperature from a second
 *                        channel). 0 = reference at 0 °C.
 * @return Measuring-junction temperature in °C, or NaN when the emf
 *         (after compensation) falls outside the type's table range.
 */
inline double thermocoupleTempC(ThermocoupleType type, double emfMv,
                                double coldJunctionC) noexcept {
    double eCold = thermocoupleEmfMv(type, coldJunctionC);
    if (std::isnan(eCold)) return eCold;
    double eHot = emfMv + eCold;
    switch (type) {
    case ThermocoupleType::B: return detail::tcTempB(eHot);
    case ThermocoupleType::E: return detail::tcTempE(eHot);
    case ThermocoupleType::J: return detail::tcTempJ(eHot);
    case ThermocoupleType::K: return detail::tcTempK(eHot);
    case ThermocoupleType::N: return detail::tcTempN(eHot);
    case ThermocoupleType::R: return detail::tcTempR(eHot);
    case ThermocoupleType::S: return detail::tcTempS(eHot);
    case ThermocoupleType::T: return detail::tcTempT(eHot);
    default: return detail::tcBad();
    }
}

/**
 * @brief Inverse reference function: mV -> °C without cold-junction
 *        compensation (equivalent to `coldJunctionC = 0`).
 */
inline double thermocoupleTempC(ThermocoupleType type,
                                double emfMv) noexcept {
    return thermocoupleTempC(type, emfMv, 0.0);
}

} // namespace tether::control::thermal
