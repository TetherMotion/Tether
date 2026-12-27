/**
 * @file Bernstein.cpp
 * @brief Implementation of tether::motion::bernstein (see header for docs).
 *
 * Equation numbers (G.x) refer to docs/motion/GeometryFoundations.md.
 */

#include "tether/motion_planner/geometry/Bernstein.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace tether::motion::bernstein {

namespace {

// Binomial coefficient as double (exact for n ≤ ~50 in double precision).
double binom(int n, int k) {
    if (k < 0 || k > n) return 0.0;
    if (k > n - k) k = n - k;
    double result = 1.0;
    for (int i = 1; i <= k; ++i) {
        result = result * static_cast<double>(n - k + i) / static_cast<double>(i);
    }
    return result;
}

constexpr int kMaxSubdivisionDepth = 60;

void isolateRecursive(const std::vector<double>& coeffs, double lo, double hi,
                      double tol, int depth,
                      std::vector<std::pair<Interval, bool>>& out) {
    // Convex-hull pruning: strict single sign ⇒ no root inside (eq. (G.6)).
    double mn = coeffs[0], mx = coeffs[0];
    for (double c : coeffs) {
        mn = std::min(mn, c);
        mx = std::max(mx, c);
    }
    if (mn > 0.0 || mx < 0.0) return;

    // Descartes termination: sign variation of the Bernstein coefficients
    // bounds the number of roots inside the interval counting multiplicity
    // (variation minus root count is a nonnegative even number — the
    // variation-diminishing property of the Bernstein basis). Variation
    // exactly 1 therefore certifies exactly one root: the interval is
    // already a valid bracket and subdivision can stop immediately,
    // regardless of width. Exact zeros are skipped by convention (they
    // contribute no sign change). Without this rule every bracket was
    // refined to the full tolerance depth (~30 levels for 1e-9) even
    // though the root was already isolated many levels earlier.
    int variation = 0;
    int lastSign = 0;
    for (double c : coeffs) {
        const int s = (c > 0.0) ? 1 : (c < 0.0) ? -1 : 0;
        if (s == 0) continue;
        if (lastSign != 0 && s != lastSign) ++variation;
        lastSign = s;
    }
    if (variation == 1) {
        out.push_back({{lo, hi}, true});
        return;
    }

    if (hi - lo <= tol || depth >= kMaxSubdivisionDepth) {
        out.push_back({{lo, hi}, false});
        return;
    }

    const double mid = 0.5 * (lo + hi);
    auto halves = subdivide(coeffs, 0.5);
    isolateRecursive(halves.first, lo, mid, tol, depth + 1, out);
    isolateRecursive(halves.second, mid, hi, tol, depth + 1, out);
}

} // namespace

double evaluate(const std::vector<double>& coeffs, double t) {
    // De Casteljau: repeated linear interpolation of the coefficients.
    if (coeffs.empty()) return 0.0;
    // Root polish evaluates high-degree envelope polynomials at extreme
    // frequency. Keep the scratch triangle row on the stack for production
    // degrees; the update order (and therefore every rounded result) is
    // identical to the vector implementation below.
    constexpr std::size_t kStackCoeffs = 257;
    if (coeffs.size() <= kStackCoeffs) {
        std::array<double, kStackCoeffs> d{};
        std::copy(coeffs.begin(), coeffs.end(), d.begin());
        const std::size_t n = coeffs.size() - 1;
        for (std::size_t r = 1; r <= n; ++r) {
            for (std::size_t i = 0; i + r <= n; ++i) {
                d[i] = (1.0 - t) * d[i] + t * d[i + 1];
            }
        }
        return d[0];
    }
    std::vector<double> d(coeffs);
    const std::size_t n = d.size() - 1;
    for (std::size_t r = 1; r <= n; ++r) {
        for (std::size_t i = 0; i + r <= n; ++i) {
            d[i] = (1.0 - t) * d[i] + t * d[i + 1];
        }
    }
    return d[0];
}

std::vector<double> derivative(const std::vector<double>& coeffs) {
    if (coeffs.size() < 2) return {0.0};
    const double n = static_cast<double>(coeffs.size() - 1);
    std::vector<double> out(coeffs.size() - 1);
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = n * (coeffs[i + 1] - coeffs[i]); // eq. (G.4)
    }
    return out;
}

std::pair<std::vector<double>, std::vector<double>>
subdivide(const std::vector<double>& coeffs, double t) {
    if (coeffs.empty()) return {{}, {}};
    // Full De Casteljau triangle in one flat row-major scratch buffer —
    // a single allocation instead of n+1 nested vectors. Row r occupies
    // offsets r*(n+1) .. r*(n+1)+(n−r). left edge = first column,
    // right edge = last column (eq. De Casteljau).
    const std::size_t n = coeffs.size() - 1;
    const std::size_t w = n + 1;
    std::vector<double> d(w * w);
    for (std::size_t i = 0; i <= n; ++i) d[i] = coeffs[i];
    const double u = 1.0 - t;
    for (std::size_t r = 1; r <= n; ++r) {
        const std::size_t row = r * w, prev = (r - 1) * w;
        for (std::size_t i = 0; i + r <= n; ++i) {
            d[row + i] = u * d[prev + i] + t * d[prev + i + 1];
        }
    }
    std::vector<double> left(w), right(w);
    for (std::size_t i = 0; i <= n; ++i) {
        left[i] = d[i * w];
        right[i] = d[(n - i) * w + i];
    }
    return {std::move(left), std::move(right)};
}

std::vector<double> multiply(const std::vector<double>& a,
                             const std::vector<double>& b) {
    if (a.empty() || b.empty()) return {};
    const int m = static_cast<int>(a.size()) - 1;
    const int n = static_cast<int>(b.size()) - 1;
    // Exactly-zero operands occur systematically for embedded stationary
    // axes. Their convolution is exactly zero; constructing the shaped zero
    // directly avoids a quadratic pass (and all binomial setup) without
    // changing any nonzero arithmetic.
    const bool zeroA = std::all_of(a.begin(), a.end(),
                                   [](double c) { return c == 0.0; });
    const bool zeroB = zeroA ? false : std::all_of(b.begin(), b.end(),
                                   [](double c) { return c == 0.0; });
    if (zeroA || zeroB) return std::vector<double>(m + n + 1, 0.0);
    // The coefficient rows are reused by every output coefficient. Evaluating
    // binom() independently inside the convolution makes each product
    // quartic in the polynomial degree; tabulating the exact same recurrence
    // once keeps the arithmetic (and therefore the rounding) unchanged while
    // reducing the setup cost to quadratic.
    std::vector<double> binomA(m + 1), binomB(n + 1), binomAB(m + n + 1);
    for (int i = 0; i <= m; ++i) binomA[i] = binom(m, i);
    for (int j = 0; j <= n; ++j) binomB[j] = binom(n, j);
    for (int k = 0; k <= m + n; ++k) binomAB[k] = binom(m + n, k);
    std::vector<double> out(m + n + 1, 0.0);
    for (int k = 0; k <= m + n; ++k) {
        double sum = 0.0;
        const int iLo = std::max(0, k - n);
        const int iHi = std::min(m, k);
        for (int i = iLo; i <= iHi; ++i) {
            const int j = k - i;
            // eq. (G.7): C(m,i)·C(n,j)/C(m+n,k)
            sum += binomA[i] * binomB[j] / binomAB[k] * a[i] * b[j];
        }
        out[k] = sum;
    }
    return out;
}

std::vector<double> powerToBernstein(const std::vector<double>& power) {
    if (power.empty()) return {};
    const int n = static_cast<int>(power.size()) - 1;
    std::vector<double> out(n + 1, 0.0);
    for (int i = 0; i <= n; ++i) {
        double sum = 0.0;
        for (int j = 0; j <= i; ++j) {
            sum += power[j] * binom(i, j) / binom(n, j); // eq. (G.8)
        }
        out[i] = sum;
    }
    return out;
}

std::vector<double> bernsteinToPower(const std::vector<double>& coeffs) {
    if (coeffs.empty()) return {};
    const int n = static_cast<int>(coeffs.size()) - 1;
    std::vector<double> out(n + 1, 0.0);
    for (int m = 0; m <= n; ++m) {
        double sum = 0.0;
        for (int i = 0; i <= m; ++i) {
            const double sign = ((m - i) % 2 == 0) ? 1.0 : -1.0;
            sum += coeffs[i] * binom(n, i) * binom(n - i, m - i) * sign; // (G.9)
        }
        out[m] = sum;
    }
    return out;
}

namespace {

// Value and derivative of one Bernstein polynomial from a single De
// Casteljau triangle. The value recurrence is identical to evaluate();
// the derivative uses the standard penultimate-row relation
// B'(t) = n·(b_1^{n-1} − b_0^{n-1}). Root polishing is safeguarded by
// bisection, so the derivative only chooses the Newton step — the sign and
// bracket decisions still come from the unchanged value recurrence.
std::pair<double, double> evaluateWithDerivative(
    const std::vector<double>& coeffs, const std::vector<double>& derivCoeffs,
    double t) {
    if (coeffs.empty()) return {0.0, 0.0};
    const std::size_t n = coeffs.size() - 1;
    if (n == 0) return {coeffs[0], 0.0};
    if (n == 1) return {evaluate(coeffs, t), coeffs[1] - coeffs[0]};
    constexpr std::size_t kStackCoeffs = 257;
    if (coeffs.size() > kStackCoeffs) {
        return {evaluate(coeffs, t), evaluate(derivCoeffs, t)};
    }
    std::array<double, kStackCoeffs> d{};
    std::copy(coeffs.begin(), coeffs.end(), d.begin());
    double pen0 = 0.0, pen1 = 0.0;
    for (std::size_t r = 1; r <= n; ++r) {
        for (std::size_t i = 0; i + r <= n; ++i) {
            d[i] = (1.0 - t) * d[i] + t * d[i + 1];
        }
        if (r + 1 == n) {
            pen0 = d[0];
            pen1 = d[1];
        }
    }
    return {d[0], static_cast<double>(n) * (pen1 - pen0)};
}

} // namespace

double polishRoot(const std::vector<double>& coeffs,
                const std::vector<double>& derivativeCoeffs,
                double lo, double hi) {
    double fLo = evaluate(coeffs, lo);
    double fHi = evaluate(coeffs, hi);
    if (fLo == 0.0) return lo;
    if (fHi == 0.0) return hi;

    double t = 0.5 * (lo + hi);
    double brLo = lo, brHi = hi;
    double fBrLo = fLo;
    const bool haveSignChange = (fLo < 0.0) != (fHi < 0.0);

    for (int i = 0; i < 60; ++i) {
        const auto [fv, dfv] = evaluateWithDerivative(
            coeffs, derivativeCoeffs, t);
        if (fv == 0.0) return t;
        if (haveSignChange) {
            if ((fv < 0.0) == (fBrLo < 0.0)) {
                brLo = t;
                fBrLo = fv;
            } else {
                brHi = t;
            }
        }
        double tn = t;
        if (dfv != 0.0) tn = t - fv / dfv;
        const double guardLo = haveSignChange ? brLo : lo;
        const double guardHi = haveSignChange ? brHi : hi;
        if (!(tn > guardLo && tn < guardHi)) {
            tn = 0.5 * (guardLo + guardHi);
        }
        if (std::abs(tn - t) <= 1e-15 ||
            (haveSignChange && brHi - brLo <= 1e-15)) {
            t = tn;
            break;
        }
        t = tn;
    }
    return t;
}

std::vector<Interval> isolateRoots(const std::vector<double>& coeffs,
                                   double tol) {
    if (!(tol > 0.0)) {
        throw std::invalid_argument("bernstein::isolateRoots: tol must be > 0");
    }
    if (coeffs.empty()) return {};

    // Degenerate zero polynomial: every point is a root; report the whole
    // interval once (callers special-case this).
    bool allZero = true;
    for (double c : coeffs) {
        if (c != 0.0) {
            allZero = false;
            break;
        }
    }
    if (allZero) return {{0.0, 1.0}};

    std::vector<std::pair<Interval, bool>> raw;
    isolateRecursive(coeffs, 0.0, 1.0, tol, 0, raw);

    // Merge adjacent/overlapping dyadic intervals: they cover one root or an
    // unresolvable cluster (documented near-multiple-root behavior).
    // A variation-1-certified interval provably contains exactly one root
    // and must never merge with a neighbour — the neighbour either covers a
    // DISTINCT root (merging would drop one of them from the candidate set
    // downstream, where each bracket is polished to a single root) or the
    // same boundary root (polishing both is redundant but harmless).
    // Tolerance-terminated narrow intervals keep the original merge
    // semantics for unresolvable clusters.
    // Track which output intervals are certified single-root: they must
    // never absorb a neighbour — the neighbour may cover a DISTINCT root,
    // and each bracket is polished to only one root downstream, so merging
    // would silently drop roots from the candidate set. Uncertified narrow
    // intervals merge among themselves exactly as before (boundary-root
    // duplicates and the documented cluster behavior). When a certified
    // and an uncertified interval are adjacent they may cover the same
    // boundary root — leaving both in place costs one duplicate polish,
    // which is harmless to the exactness of any min/max selection.
    std::vector<Interval> merged;
    std::vector<bool> mergCert;
    auto absorbable = [&](std::size_t idx) {
        return idx < mergCert.size() && !mergCert[idx];
    };
    for (const auto& [iv, certified] : raw) {
        if (!merged.empty() && iv.lo <= merged.back().hi + tol &&
            absorbable(merged.size() - 1) && !certified) {
            merged.back().hi = std::max(merged.back().hi, iv.hi);
        } else {
            merged.push_back(iv);
            mergCert.push_back(certified);
        }
    }
    return merged;
}

} // namespace tether::motion::bernstein
