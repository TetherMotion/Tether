/**
 * @file FeedforwardLaw.hpp
 * @brief Mathematical interface between velocity-feedforward compensation
 *        laws (the pressure-advance family) and velocity planning.
 *
 * @details
 * Every pressure-advance-style compensation shares one mathematical form:
 * the physical axis position is the nominal position plus an offset that
 * depends on the instantaneous axis velocity,
 *
 *   p_phys(t) = p(t) + f(v(t)),        v = dp/dt
 *
 * so the demand the hardware actually executes is differentiated into the
 * next higher derivative at every level, with coefficients given by the
 * derivatives of the compensation law f:
 *
 *   v_phys = v + f'(v)·a
 *   a_phys = a + f'(v)·j + f''(v)·a²
 *   j_phys = j + f'(v)·s + 3f''(v)·a·j + f'''(v)·a³
 *
 * Classic linear PA is the degenerate member f(v) = c·v with constant
 * gain f' = c and vanishing higher derivatives — it is what the original
 * coupled-constraint implementation hard-coded. This interface is the
 * general contract: the planner asks the law for its derivatives at the
 * instantaneous axis velocity and folds them into the constraint algebra;
 * the law family (linear / power-law / Cross-WLF / user models) is free
 * to supply them by closed form, algebraic evaluation, or exact calculus
 * on an interpolant.
 *
 * Implementation notes for law authors:
 *
 * - The planner evaluates the law at the *nominal* (unsmoothed) axis
 *   velocity. Application-side smoothing only attenuates demand peaks,
 *   so constraining the unsmoothed kinematics is the conservative side
 *   of the approximation for the linear case and a small second-order
 *   one for strongly nonlinear laws (documented in
 *   docs/extrusion/PressureAdvance.md).
 * - Laws must be value-semantics-safe behind shared_ptr<const>: the
 *   planner copies axis-limit structures freely; laws are immutable
 *   after construction.
 * - One-sidedness and clamping are part of the law: extrusion pressure
 *   laws return a zero evaluation for non-positive velocity and constant
 *   offsets (vanishing derivatives) beyond their compensation clamp,
 *   reproducing the application-side semantics exactly.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace MotionPlanner {

/**
 * @brief Value/derivative jet of a compensation law at one velocity.
 *
 * Units for an axis whose position is measured in mm:
 * f0 [mm], f1 [s], f2 [s²/mm], f3 [s³/mm²].
 */
struct FeedforwardLawEval {
    double f0 = 0.0; /**< Offset f(v) — usually not needed by the planner
                          but central for inspection and certification. */
    double f1 = 0.0; /**< Effective coupling gain f'(v) [s]. */
    double f2 = 0.0; /**< Second derivative f''(v). */
    double f3 = 0.0; /**< Third derivative f'''(v). */
};

/**
 * @brief Abstract compensation law f(v) with analytic derivatives.
 *
 * The contract the velocity planner's coupled-constraint evaluation
 * depends on. Implementations must be cheap (hot bisection loops) and
 * exact where the model allows it.
 */
class FeedforwardLaw {
public:
    virtual ~FeedforwardLaw() = default;

    /**
     * @brief Evaluate the law's value and first three derivatives.
     * @param axisVelocity Nominal axis velocity v [mm/s] (signed).
     * @return Derivative jet at v.
     */
    virtual FeedforwardLawEval evaluate(double axisVelocity) const = 0;

    /**
     * @brief Upper bound of |f'| over the velocity interval (0, vMax].
     *
     * Used for worst-case reserves that must hold over an operating
     * range rather than at one velocity (the jerk/snap coincidence
     * reserves). Implementations must not under-estimate: when in
     * doubt, return the larger value.
     */
    virtual double maxGain(double vMax) const = 0;

    /**
     * @brief Derivative jet at the velocity of maximum gain within
     * (0, vMax].
     *
     * The velocity planner constrains piece-uniform control bounds
     * (accel/jerk) that apply across every velocity a pulse transits —
     * acceleration phases span the whole range from rest to cruise.
     * For velocity-dependent laws the coupling coefficients must
     * therefore be evaluated at the worst-case velocity within the
     * range, not the instantaneous one: the amplification during the
     * low-velocity (or high-velocity, depending on the law) transient
     * is otherwise invisible to constraint evaluation, because probes
     * sit at the locally feasible velocity. This is exact for linear
     * laws and the physically correct treatment for the uniform-bound
     * architecture — see docs/extrusion/PressureAdvance.md.
     *
     * The jet is self-consistent: all derivatives are evaluated at the
     * single velocity where |f′| is maximal, so signs and cross-terms
     * are exactly those of the true law at that velocity. The higher
     * derivatives f″ and f‴ attain their own maxima at different
     * velocities in general — the planner covers those independently
     * through maxAbsSecondDeriv/maxAbsThirdDeriv, so no residual
     * escape remains within the worst-case-interval model.
     */
    virtual FeedforwardLawEval evalAtMaxGain(double vMax) const = 0;

    /**
     * @brief Worst-case |f″| over the velocity interval (0, vMax].
     *
     * The physical acceleration demand contains the quadratic term
     * f″(v)·a² whose coefficient — unlike the gain — is generally
     * *not* maximized at the maximum-gain velocity. Piece-uniform
     * control bounds must cover its worst magnitude over the whole
     * transit range independently. Implementations must not
     * under-estimate.
     */
    virtual double maxAbsSecondDeriv(double vMax) const = 0;

    /**
     * @brief Worst-case |f‴| over the velocity interval (0, vMax].
     *
     * Worst-case coverage for the cubic term f‴(v)·a³ in the physical
     * jerk demand. See maxAbsSecondDeriv.
     */
    virtual double maxAbsThirdDeriv(double vMax) const = 0;

    /**
     * @brief Exact linear coefficient when the law is purely linear.
     * @param c Output coefficient [s] when linear.
     * @return true if f(v) = c·v exactly (two-sided).
     */
    virtual bool linearCoefficient(double& c) const {
        (void)c;
        return false;
    }
};

/**Shared immutable handle as stored in axis limits. */
using FeedforwardLawPtr = std::shared_ptr<const FeedforwardLaw>;

/**
 * @brief Linear law f(v) = c·v — classic pressure advance.
 *
 * Two-sided (applies for either velocity sign), matching the linear-PA
 * application semantics. All higher derivatives vanish, which makes the
 * generalized constraint algebra degenerate exactly to the original
 * coupled-linear form.
 */
class LinearFeedforwardLaw final : public FeedforwardLaw {
public:
    explicit LinearFeedforwardLaw(double coefficientSeconds)
        : c_(coefficientSeconds) {}

    FeedforwardLawEval evaluate(double axisVelocity) const override {
        FeedforwardLawEval e;
        e.f0 = c_ * axisVelocity;
        e.f1 = c_;
        return e;
    }

    double maxGain(double vMax) const override {
        (void)vMax;
        return std::abs(c_);
    }

    FeedforwardLawEval evalAtMaxGain(double vMax) const override {
        // Constant gain — the jet is velocity-independent.
        return evaluate(vMax);
    }

    double maxAbsSecondDeriv(double vMax) const override {
        (void)vMax;
        return 0.0;
    }

    double maxAbsThirdDeriv(double vMax) const override {
        (void)vMax;
        return 0.0;
    }

    bool linearCoefficient(double& c) const override {
        c = c_;
        return true;
    }

    double coefficient() const { return c_; }

private:
    double c_;
};

/**
 * @brief Power-law extrusion pressure law with low-end regularization.
 *
 * Reproduces the application-side power-law pressure advance
 * (`PowerLawPressureAdvance`):
 *
 *   f(v) = K·(A·v)^n      for 0 < v < v_clamp
 *   f(v) = clamp          for v ≥ v_clamp   (constant — derivatives zero)
 *   f(v) = 0              for v ≤ 0         (one-sided: no compensation
 *                                             for reverse flow)
 *
 * with K = baseGain [filament-mm/(mm³/s)ⁿ], A the filament cross-section
 * [mm²], n the flow index.
 *
 * ## Low-end regularization
 *
 * For shear-thinning fluids (n < 1) the idealized gain f'(v) ∝ v^(n-1)
 * diverges as v → 0⁺ — an artifact of the power-law idealization that
 * real rheology does not have (Cross-type models have a finite
 * zero-shear viscosity, i.e. a finite gain at zero flow). Left
 * unregularized, the divergence would make motion planning infeasible
 * at ramp start while buying no real torque accuracy: the spike is a
 * measure-zero impulse that the application-side smoothing in any case
 * attenuates. Below `regularizationVelocity` the law is therefore
 * continued linearly with the gain frozen at the threshold:
 *
 *   f(v) = K·(A·v_reg)ⁿ · v/v_reg,     0 < v < v_reg
 *
 * which keeps f and f' continuous and caps the gain at f'(v_reg).
 * Choose v_reg small compared to the operating range but large compared
 * to the velocity noise floor; the default (1 mm/s of filament) is a
 * physically reasonable compromise documented in
 * docs/extrusion/PressureAdvance.md.
 */
class PowerLawFeedforward final : public FeedforwardLaw {
public:
    /**
     * @param baseGain K [filament-mm/(mm³/s)ⁿ] — application `baseGain`.
     * @param flowIndex n [-].
     * @param filamentAreaMm2 A [mm²].
     * @param maxCompensationMm Clamp on the absolute offset [mm]
     *        (application `maxCompensation`).
     * @param regularizationVelocity Low-end linearization threshold
     *        [mm/s of filament]; 0 disables regularization (exact but
     *        divergent for n < 1 — use only when n ≥ 1).
     */
    PowerLawFeedforward(double baseGain, double flowIndex,
                        double filamentAreaMm2,
                        double maxCompensationMm,
                        double regularizationVelocity = 1.0)
        : K_(baseGain), n_(flowIndex), A_(filamentAreaMm2),
          maxComp_(maxCompensationMm), vReg_(regularizationVelocity) {
        // Clamp velocity: the velocity at which the unclamped law first
        // reaches the compensation clamp. Beyond it the offset is
        // constant and all derivatives vanish.
        vClamp_ = 0.0;
        if (K_ > 0.0 && n_ > 0.0 && A_ > 0.0 && maxComp_ > 0.0) {
            // K·(A·v)^n = maxComp  ⇒  v = (maxComp/K)^(1/n) / A
            vClamp_ = std::pow(maxComp_ / K_, 1.0 / n_) / A_;
        }
    }

    FeedforwardLawEval evaluate(double v) const override {
        FeedforwardLawEval e;
        if (v <= 0.0 || K_ <= 0.0 || A_ <= 0.0 || n_ <= 0.0) return e;

        // Clamped region: constant offset, zero derivatives.
        if (vClamp_ > 0.0 && v >= vClamp_) {
            e.f0 = maxComp_;
            return e;
        }

        const double reg = effectiveRegularization();
        if (reg > 0.0 && v < reg) {
            // Linearized low end: f = f(reg)·v/reg — slope f(reg)/reg
            // (NOT the divergent exact derivative; frozen gain).
            const double fReg = K_ * std::pow(A_ * reg, n_);
            const double slope = fReg / reg;
            e.f0 = slope * v;
            e.f1 = slope;
            return e;  // f2 = f3 = 0 in the linearized region
        }

        // Exact power law.
        const double An = std::pow(A_, n_);
        const double vn1 = std::pow(v, n_ - 1.0);
        const double vn2 = std::pow(v, n_ - 2.0);
        const double vn3 = std::pow(v, n_ - 3.0);
        e.f0 = K_ * An * v * vn1;           // K·(A v)^n
        e.f1 = K_ * n_ * An * vn1;          // K·n·Aⁿ·v^(n-1)
        e.f2 = K_ * n_ * (n_ - 1.0) * An * vn2;
        e.f3 = K_ * n_ * (n_ - 1.0) * (n_ - 2.0) * An * vn3;
        return e;
    }

    double maxGain(double vMax) const override {
        if (K_ <= 0.0 || A_ <= 0.0 || n_ <= 0.0 || vMax <= 0.0) return 0.0;
        const double reg = effectiveRegularization();
        // Candidate velocities for the gain maximum: the exact power
        // region is monotone in v (direction set by n−1), the frozen
        // linear region has constant secant gain f(vReg)/vReg. Check
        // the power-region endpoints and the frozen gain.
        double vHi = vMax;
        if (vClamp_ > 0.0) vHi = std::min(vHi, vClamp_);
        double best = 0.0;
        if (reg > 0.0 && vMax > 0.0) {
            const double fReg = K_ * std::pow(A_ * reg, n_);
            best = fReg / reg;  // frozen secant gain below vReg
        }
        if (vHi > reg) {
            // Exact power gain at the power-region endpoints.
            const double gLo = K_ * n_ * std::pow(A_, n_) *
                               std::pow(std::max(reg, 1e-12), n_ - 1.0);
            const double gHi = K_ * n_ * std::pow(A_, n_) *
                               std::pow(vHi, n_ - 1.0);
            best = std::max(best, std::max(gLo, gHi));
        } else if (reg <= 0.0 && vHi > 0.0) {
            const double gHi = K_ * n_ * std::pow(A_, n_) *
                               std::pow(vHi, n_ - 1.0);
            const double gLo = K_ * n_ * std::pow(A_, n_) *
                               std::pow(1e-9, n_ - 1.0);
            best = std::max(gLo, gHi);
        }
        return best;
    }

    FeedforwardLawEval evalAtMaxGain(double vMax) const override {
        if (n_ < 1.0) {
            // Shear-thinning: the gain is largest in the linearized
            // low-end region, where it equals the frozen secant slope
            // f(vReg)/vReg everywhere. Note the power-side derivative
            // at vReg is only n× that value (the secant continuation
            // is continuous in f but not in f′), so evaluating AT vReg
            // would understate the worst case by 1/n — evaluate
            // strictly inside the linearized region instead. The
            // transit interval (0, vMax] always reaches this region.
            const double reg = effectiveRegularization();
            if (reg > 0.0) {
                return evaluate(std::min(vMax, reg) * 0.5);
            }
            // Unregularized: divergent toward zero — evaluate at the
            // smallest nonzero velocity of interest.
            return evaluate(std::min(vMax, 1e-6));
        }
        // n ≥ 1: gain monotone increasing — worst case at the range
        // end, unless the clamp kills it first. The clamped region has
        // zero gain, so the maximum is at the clamp edge when the
        // range extends beyond it.
        double v = vMax;
        if (vClamp_ > 0.0) {
            v = std::min(vMax, vClamp_ * (1.0 - 1e-12));
        }
        return evaluate(v);
    }

    double maxAbsSecondDeriv(double vMax) const override {
        // |f″| = |K·n·(n−1)|·Aⁿ·v^(n−2) in the unclamped power region,
        // zero in the regularized linear continuation and beyond the
        // clamp. Monotone in v within the power region (direction
        // depends on n−2), so the worst case is at one of the boundary
        // velocities of the power region: just above vReg or at the
        // range end (clamped at vClamp).
        if (K_ <= 0.0 || A_ <= 0.0 || n_ <= 0.0) return 0.0;
        const double coef = std::abs(K_ * n_ * (n_ - 1.0)) *
                            std::pow(A_, n_);
        if (coef == 0.0) return 0.0;  // n = 1 exactly: linear
        const double reg = effectiveRegularization();
        double vLo = (reg > 0.0) ? reg : 1e-9;
        double vHi = vMax;
        if (vClamp_ > 0.0) vHi = std::min(vHi, vClamp_);
        if (!(vHi > vLo)) {
            // Range inside the regularized/clamped region: |f″| = 0,
            // except right at vReg where the power side applies.
            return (reg > 0.0 && vMax >= reg)
                       ? coef * std::pow(reg, n_ - 2.0)
                       : 0.0;
        }
        return coef * std::max(std::pow(vLo, n_ - 2.0),
                               std::pow(vHi, n_ - 2.0));
    }

    double maxAbsThirdDeriv(double vMax) const override {
        if (K_ <= 0.0 || A_ <= 0.0 || n_ <= 0.0) return 0.0;
        const double coef =
            std::abs(K_ * n_ * (n_ - 1.0) * (n_ - 2.0)) *
            std::pow(A_, n_);
        if (coef == 0.0) return 0.0;
        const double reg = effectiveRegularization();
        double vLo = (reg > 0.0) ? reg : 1e-9;
        double vHi = vMax;
        if (vClamp_ > 0.0) vHi = std::min(vHi, vClamp_);
        if (!(vHi > vLo)) {
            return (reg > 0.0 && vMax >= reg)
                       ? coef * std::pow(reg, n_ - 3.0)
                       : 0.0;
        }
        return coef * std::max(std::pow(vLo, n_ - 3.0),
                               std::pow(vHi, n_ - 3.0));
    }

private:
    double effectiveRegularization() const {
        // The linear low-end continuation is the physical zero-shear
        // Newtonian behavior of every real fluid — the power law is an
        // idealization of the shear-dominated region only. It applies
        // for all n: for n < 1 it caps the divergent gain; for n > 1
        // it caps the divergent curvatures f″ ∝ v^(n−2), f‴ ∝ v^(n−3)
        // (the gain itself is small there but its derivatives are not);
        // for n = 1 it coincides with the exact law exactly.
        return vReg_;
    }

    double K_, n_, A_, maxComp_, vReg_, vClamp_ = 0.0;
};

/**
 * @brief Compensation law tabulated as a natural cubic spline with exact
 * piecewise-polynomial derivatives.
 *
 * This is the vehicle for compensation laws whose pressure/flow relation
 * has no closed form — Cross-WLF being the canonical case: the exact
 * numerical inversion of the rheology model is sampled densely over the
 * operating range, and the spline reproduces it with small interpolation
 * error while yielding analytically exact derivatives of the interpolant
 * (a far better fidelity/tractability trade than differentiating the
 * bilinear runtime LUT, whose derivatives are piecewise-constant).
 *
 * Construction contract:
 *
 * - `velocities`: ascending axis-velocity grid [mm/s], positive,
 *   covering the operating range of interest.
 * - `offsets`: the law's offset f(v) at each grid point [mm] — already
 *   including compressibility scaling, filament-area conversion, etc.
 * - Below the first grid point and for negative velocities the law is
 *   one-sided zero (extrusion semantics); beyond the last grid point the
 *   offset is held constant (derivatives vanish), reproducing clamp
 *   behavior when the grid covers the clamped region.
 */
class SplineFeedforwardLaw final : public FeedforwardLaw {
public:
    SplineFeedforwardLaw(std::vector<double> velocities,
                         std::vector<double> offsets)
        : x_(std::move(velocities)), y_(std::move(offsets)) {
        buildSpline();
    }

    FeedforwardLawEval evaluate(double v) const override {
        FeedforwardLawEval e;
        const size_t n = x_.size();
        if (n < 2 || v <= 0.0) return e;
        if (v >= x_.back()) {
            e.f0 = y_.back();
            return e;  // constant extrapolation: derivatives zero
        }
        // Locate interval (binary search; n is small).
        size_t lo = 0, hi = n - 1;
        while (hi - lo > 1) {
            const size_t mid = (lo + hi) / 2;
            if (x_[mid] <= v) lo = mid; else hi = mid;
        }
        const double dx = v - x_[lo];
        // Spline piece: S = a + b·dx + c·dx² + d·dx³ in local offset dx.
        const double a = coefA_[lo], b = coefB_[lo],
                     c = coefC_[lo], d = coefD_[lo];
        e.f0 = a + b * dx + c * dx * dx + d * dx * dx * dx;
        e.f1 = b + 2.0 * c * dx + 3.0 * d * dx * dx;
        e.f2 = 2.0 * c + 6.0 * d * dx;
        e.f3 = 6.0 * d;
        return e;
    }

    double maxGain(double vMax) const override {
        // The spline's f' is piecewise-quadratic; its maximum over the
        // range occurs at knots or interval vertex points. Exact scan —
        // cost is paid once per reserve computation, not per iteration.
        double best = 0.0;
        const size_t n = x_.size();
        if (n < 2) return 0.0;
        const double vEnd = std::min(vMax, x_.back());
        for (size_t i = 0; i + 1 < n && x_[i] < vEnd; ++i) {
            const double x0 = x_[i];
            const double x1 = std::min(x_[i + 1], vEnd);
            // f' quadratic in dx: vertex where f''=0 → dx = -c/(3d).
            const double b = coefB_[i], c = coefC_[i], d = coefD_[i];
            auto gainAt = [&](double dxv) {
                return std::abs(b + 2.0 * c * dxv + 3.0 * d * dxv * dxv);
            };
            best = std::max(best, gainAt(x0 - x0));
            best = std::max(best, gainAt(x1 - x0));
            if (std::abs(d) > 1e-30) {
                const double dxv = -c / (3.0 * d);
                if (x0 + dxv > x0 && x0 + dxv < x1) {
                    best = std::max(best, gainAt(dxv));
                }
            }
        }
        return best;
    }

    FeedforwardLawEval evalAtMaxGain(double vMax) const override {
        // Scan knots and per-interval vertex points for the exact
        // argmax of |f′| within the range, then evaluate the full jet
        // there. f′ is piecewise-quadratic so this is exact.
        double bestV = 0.0, bestGain = -1.0;
        const size_t n = x_.size();
        if (n < 2) return {};
        const double vEnd = std::min(vMax, x_.back());
        for (size_t i = 0; i + 1 < n && x_[i] < vEnd; ++i) {
            const double x0 = x_[i];
            const double x1 = std::min(x_[i + 1], vEnd);
            const double b = coefB_[i], c = coefC_[i], d = coefD_[i];
            auto gainAt = [&](double dxv) {
                return std::abs(b + 2.0 * c * dxv + 3.0 * d * dxv * dxv);
            };
            auto consider = [&](double dxv) {
                const double gn = gainAt(dxv);
                if (gn > bestGain) {
                    bestGain = gn;
                    bestV = x0 + dxv;
                }
            };
            consider(0.0);
            consider(x1 - x0);
            if (std::abs(d) > 1e-30) {
                const double dxv = -c / (3.0 * d);
                if (x0 + dxv > x0 && x0 + dxv < x1) consider(dxv);
            }
        }
        if (bestV <= 0.0) return {};
        return evaluate(bestV);
    }

    double maxAbsSecondDeriv(double vMax) const override {
        // f″ is piecewise-linear in dx per interval — extremal at
        // interval endpoints. Exact scan.
        double best = 0.0;
        const size_t n = x_.size();
        if (n < 2) return 0.0;
        const double vEnd = std::min(vMax, x_.back());
        for (size_t i = 0; i + 1 < n && x_[i] < vEnd; ++i) {
            const double x1 = std::min(x_[i + 1], vEnd);
            const double c = coefC_[i], d = coefD_[i];
            best = std::max(best, std::abs(2.0 * c));
            best = std::max(best,
                            std::abs(2.0 * c + 6.0 * d * (x1 - x_[i])));
        }
        return best;
    }

    double maxAbsThirdDeriv(double vMax) const override {
        // f‴ = 6d piecewise-constant — exact scan.
        double best = 0.0;
        const size_t n = x_.size();
        if (n < 2) return 0.0;
        const double vEnd = std::min(vMax, x_.back());
        for (size_t i = 0; i + 1 < n && x_[i] < vEnd; ++i) {
            best = std::max(best, std::abs(6.0 * coefD_[i]));
        }
        return best;
    }

private:
    /**
     * @brief Natural cubic spline coefficients, local-form per interval.
     *
     * Standard Burden–Faires tridiagonal solve; coefC is the polynomial
     * coefficient of dx² directly (half the second-derivative knot value).
     */
    void buildSpline() {
        const size_t n = x_.size();
        coefA_.assign(n, 0.0);
        coefB_.assign(n, 0.0);
        coefC_.assign(n, 0.0);
        coefD_.assign(n, 0.0);
        if (n < 2) return;
        std::vector<double> h(n > 1 ? n - 1 : 0, 0.0);
        for (size_t i = 0; i + 1 < n; ++i) h[i] = x_[i + 1] - x_[i];
        std::vector<double> alpha(n, 0.0);
        for (size_t i = 1; i + 1 < n; ++i) {
            alpha[i] = 3.0 * (y_[i + 1] - y_[i]) / h[i] -
                       3.0 * (y_[i] - y_[i - 1]) / h[i - 1];
        }
        std::vector<double> l(n, 1.0), mu(n, 0.0), z(n, 0.0), c(n, 0.0);
        // Natural boundary conditions: l[0]=1, mu[0]=z[0]=c[n-1]=0.
        for (size_t i = 1; i + 1 < n; ++i) {
            l[i] = 2.0 * (x_[i + 1] - x_[i - 1]) - h[i - 1] * mu[i - 1];
            mu[i] = h[i] / l[i];
            z[i] = (alpha[i] - h[i - 1] * z[i - 1]) / l[i];
        }
        for (size_t jj = n - 1; jj-- > 0;) {
            c[jj] = z[jj] - mu[jj] * c[jj + 1];
        }
        for (size_t i = 0; i + 1 < n; ++i) {
            coefA_[i] = y_[i];
            coefB_[i] = (y_[i + 1] - y_[i]) / h[i] -
                        h[i] * (c[i + 1] + 2.0 * c[i]) / 3.0;
            coefC_[i] = c[i];
            coefD_[i] = (c[i + 1] - c[i]) / (3.0 * h[i]);
        }
    }

    std::vector<double> x_, y_;
    std::vector<double> coefA_, coefB_, coefC_, coefD_;
};

} // namespace MotionPlanner
