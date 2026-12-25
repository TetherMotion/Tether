/**
 * @file ExactPredicates.hpp
 * @brief Exact geometric predicates (orientation, in-sphere) for the
 *        mesh component — the correctness foundation of the Delaunay
 *        implementation.
 *
 * ## Why exact predicates
 *
 * Bowyer-Watson's correctness proof assumes exact arithmetic: the
 * cavity of an insertion point must be exactly the connected set of
 * simplices whose circumspheres contain it. Floating-point in-sphere
 * tests with tolerance tie-breaking are inconsistent across simplices
 * in exactly-degenerate configurations (dyadic edge midpoints,
 * cospherical grids — systematic in adaptive refinement), producing
 * non-star-shaped cavities, manifoldness violations and overlapping
 * retriangulations. This header eliminates the failure class: every
 * predicate here returns the mathematically exact sign of the exact
 * input — no tolerances, no tie-break fuzz.
 *
 * ## Method
 *
 * Doubles are dyadic rationals (mantissa × 2^exp). Scaling all
 * predicate inputs by a common power of two makes every matrix entry
 * an exact integer; the determinant sign is then computed exactly by
 * the fraction-free Bareiss algorithm over a minimal bigint. Because
 * exact evaluation is comparatively expensive, an interval-arithmetic
 * floating-point filter (outward rounding via std::nextafter — correct
 * by construction) runs first; only when the interval straddles zero
 * does the exact fallback engage. For generic (non-degenerate) input
 * the filter decides virtually always; for adversarial dyadic input
 * the exact path is still fast in absolute terms.
 *
 * Everything is dimension-generic: orientation uses the Dim×Dim edge
 * determinant, in-sphere the standard (Dim+2)×(Dim+2) lifted
 * determinant.
 */
#pragma once

#include "SimplexGeometry.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace tether::mesh::exact {

/**
 * Minimal exact signed bigint for predicate evaluation — sign-magnitude
 * with little-endian 64-bit limbs. Only what Bareiss needs: construction
 * from int64/double-mantissa, shifts, add, sub, mul, exact division,
 * sign. Not a general-purpose bigint library.
 */
class BigInt {
public:
    BigInt() = default;
    BigInt(int64_t v) {
        if (v < 0) {
            m_neg = true;
            // careful with INT64_MIN
            const uint64_t u = static_cast<uint64_t>(-(v + 1)) + 1;
            m_mag.push_back(u);
        } else {
            m_mag.push_back(static_cast<uint64_t>(v));
        }
        trim();
    }

    bool isZero() const { return m_mag.empty(); }
    int sign() const {
        if (m_mag.empty())
            return 0;
        return m_neg ? -1 : 1;
    }

    /// Left shift by n bits (multiply by 2^n).
    BigInt shl(unsigned n) const {
        if (isZero())
            return *this;
        BigInt r;
        r.m_neg = m_neg;
        const unsigned limbShift = n / 64;
        const unsigned bitShift = n % 64;
        r.m_mag.assign(limbShift, 0);
        uint64_t carry = 0;
        for (uint64_t limb : m_mag) {
            r.m_mag.push_back((limb << bitShift) | carry);
            carry = bitShift ? (limb >> (64 - bitShift)) : 0;
        }
        if (carry)
            r.m_mag.push_back(carry);
        r.trim();
        return r;
    }

    static int cmpMag(const std::vector<uint64_t>& a,
                      const std::vector<uint64_t>& b) {
        if (a.size() != b.size())
            return a.size() < b.size() ? -1 : 1;
        for (size_t i = a.size(); i-- > 0;)
            if (a[i] != b[i])
                return a[i] < b[i] ? -1 : 1;
        return 0;
    }

    static std::vector<uint64_t> addMag(const std::vector<uint64_t>& a,
                                        const std::vector<uint64_t>& b) {
        std::vector<uint64_t> out;
        out.reserve(std::max(a.size(), b.size()) + 1);
        uint64_t carry = 0;
        for (size_t i = 0; i < std::max(a.size(), b.size()) || carry; ++i) {
            const uint64_t av = i < a.size() ? a[i] : 0;
            const uint64_t bv = i < b.size() ? b[i] : 0;
            const uint64_t s = av + bv + carry;
            carry = (s < av) || (carry && s == av) ? 1 : 0;
            out.push_back(s);
        }
        return out;
    }

    /// a - b, requires a >= b magnitude-wise.
    static std::vector<uint64_t> subMag(const std::vector<uint64_t>& a,
                                        const std::vector<uint64_t>& b) {
        std::vector<uint64_t> out(a.size(), 0);
        uint64_t borrow = 0;
        for (size_t i = 0; i < a.size(); ++i) {
            const uint64_t bv = i < b.size() ? b[i] : 0;
            const uint64_t sub = bv + borrow;
            const bool borrowOut = (sub < borrow) || (a[i] < sub);
            out[i] = a[i] - sub;
            borrow = borrowOut ? 1 : 0;
        }
        // trim leading zeros
        while (!out.empty() && out.back() == 0)
            out.pop_back();
        return out;
    }

    BigInt operator+(const BigInt& o) const {
        if (isZero())
            return o;
        if (o.isZero())
            return *this;
        BigInt r;
        if (m_neg == o.m_neg) {
            r.m_mag = addMag(m_mag, o.m_mag);
            r.m_neg = m_neg;
        } else {
            const int c = cmpMag(m_mag, o.m_mag);
            if (c == 0)
                return BigInt();
            if (c > 0) {
                r.m_mag = subMag(m_mag, o.m_mag);
                r.m_neg = m_neg;
            } else {
                r.m_mag = subMag(o.m_mag, m_mag);
                r.m_neg = o.m_neg;
            }
        }
        r.trim();
        return r;
    }

    BigInt operator-(const BigInt& o) const {
        BigInt neg = o;
        if (!neg.isZero())
            neg.m_neg = !neg.m_neg;
        return *this + neg;
    }

    BigInt operator*(const BigInt& o) const {
        if (isZero() || o.isZero())
            return BigInt();
        BigInt r;
        r.m_neg = (m_neg != o.m_neg);
        r.m_mag.assign(m_mag.size() + o.m_mag.size(), 0);
        for (size_t i = 0; i < m_mag.size(); ++i) {
            uint64_t carry = 0;
            for (size_t j = 0; j < o.m_mag.size(); ++j) {
                // 64x64 -> 128 multiply via compiler intrinsic
                unsigned __int128 prod =
                    static_cast<unsigned __int128>(m_mag[i]) * o.m_mag[j] +
                    r.m_mag[i + j] + carry;
                r.m_mag[i + j] = static_cast<uint64_t>(prod);
                carry = static_cast<uint64_t>(prod >> 64);
            }
            size_t k = i + o.m_mag.size();
            while (carry) {
                unsigned __int128 s = static_cast<unsigned __int128>(r.m_mag[k]) + carry;
                r.m_mag[k] = static_cast<uint64_t>(s);
                carry = static_cast<uint64_t>(s >> 64);
                ++k;
                if (k >= r.m_mag.size() && carry) {
                    r.m_mag.push_back(0);
                }
            }
        }
        r.trim();
        return r;
    }

    /**
     * Exact division: *this / divisor, requires divisibility (and
     * nonzero divisor). Bit-by-bit long division — simple and correct;
     * Bareiss divisions in predicate use are infrequent and small.
     */
    BigInt divExact(const BigInt& divisor) const {
        // Magnitude long division, MSB-first, little-endian storage.
        const auto& num = m_mag;
        const auto& den = divisor.m_mag;
        std::vector<uint64_t> rem;
        std::vector<uint64_t> quot;
        const int totalBits = static_cast<int>(num.size()) * 64;
        for (int bit = totalBits - 1; bit >= 0; --bit) {
            // rem <<= 1 (little-endian: propagate carry upward)
            if (!rem.empty()) {
                uint64_t carry = 0;
                for (size_t i = 0; i < rem.size(); ++i) {
                    const uint64_t nc = rem[i] >> 63;
                    rem[i] = (rem[i] << 1) | carry;
                    carry = nc;
                }
                if (carry)
                    rem.push_back(carry);
            }
            // bring down the next numerator bit into bit 0
            const int limbIdx = bit / 64;
            const int bitIdx = bit % 64;
            const bool nextBit =
                limbIdx < (int)num.size() && ((num[limbIdx] >> bitIdx) & 1);
            if (nextBit) {
                if (rem.empty())
                    rem.push_back(0);
                rem[0] |= 1;
            }
            while (!rem.empty() && rem.back() == 0)
                rem.pop_back();
            // if rem >= den: rem -= den, set quotient bit
            if (!den.empty() && cmpMag(rem, den) >= 0) {
                rem = subMag(rem, den);
                const int qLimb = bit / 64;
                const int qBit = bit % 64;
                if ((int)quot.size() <= qLimb)
                    quot.resize(qLimb + 1, 0);
                quot[qLimb] |= (uint64_t{1} << qBit);
            }
        }
        BigInt r;
        r.m_mag = quot;
        r.m_neg = (m_neg != divisor.m_neg);
        r.trim();
        return r;
    }

private:
    void trim() {
        while (!m_mag.empty() && m_mag.back() == 0)
            m_mag.pop_back();
        if (m_mag.empty())
            m_neg = false;
    }
    bool m_neg = false;
    std::vector<uint64_t> m_mag; // little-endian; empty == zero
};

/**
 * Exact dyadic rational as BigInt mantissa × 2^exp — the exact value
 * of a double, plus exact arithmetic scaling helpers.
 */
struct Dyadic {
    BigInt mant;
    int exp = 0; // value = mant × 2^exp

    static Dyadic fromDouble(double x) {
        Dyadic d;
        if (x == 0.0)
            return d;
        int e;
        const double m = std::frexp(x, &e); // x = m × 2^e, m in [0.5,1)
        // mantissa integer: m × 2^53 is exact integer for normalized;
        // subnormals also fine because frexp still returns normalized frac
        const double mi = std::ldexp(m, 53);
        const int64_t mant = static_cast<int64_t>(mi); // exact
        d.mant = BigInt(mant);
        d.exp = e - 53;
        return d;
    }
};

/// Align a list of dyadics to a common exponent, returning scaled
/// integer mantissas. Values become mant × 2^minExp — exact integers.
inline std::vector<BigInt> alignToIntegers(const std::vector<Dyadic>& in,
                                           int& commonExp) {
    commonExp = 0;
    for (const auto& d : in)
        if (!d.mant.isZero())
            commonExp = std::min(commonExp, d.exp);
    std::vector<BigInt> out;
    out.reserve(in.size());
    for (const auto& d : in)
        out.push_back(d.mant.shl(static_cast<unsigned>(d.exp - commonExp)));
    return out;
}

/**
 * Exact sign of a small dense determinant whose entries are exact
 * integers (BigInt), via the fraction-free Bareiss algorithm —
 * polynomial time in the dimension, exact division at every step.
 */
inline int exactDetSignBareiss(std::vector<std::vector<BigInt>> a) {
    const int n = static_cast<int>(a.size());
    int signFlips = 0;
    BigInt prev(1);
    for (int k = 0; k < n - 1; ++k) {
        // Pivot: nonzero entry at/under (k,k), with row swaps.
        if (a[k][k].isZero()) {
            int pivot = -1;
            for (int r = k + 1; r < n; ++r)
                if (!a[r][k].isZero()) {
                    pivot = r;
                    break;
                }
            if (pivot < 0)
                return 0; // entire column zero below — singular
            std::swap(a[k], a[pivot]);
            ++signFlips;
        }
        for (int i = k + 1; i < n; ++i)
            for (int j = k + 1; j < n; ++j) {
                BigInt num = a[i][j] * a[k][k] - a[i][k] * a[k][j];
                a[i][j] = (k == 0) ? num : num.divExact(prev);
            }
        prev = a[k][k];
        // Zero the sub-diagonal column entries explicitly (they are
        // not needed further but must not pollute later steps).
        for (int i = k + 1; i < n; ++i)
            a[i][k] = BigInt();
    }
    const int s = a[n - 1][n - 1].sign();
    return (signFlips % 2) ? -s : s;
}

/// Build an exact-integer matrix from dyadic entries with per-entry
/// exponents, scaling to a common exponent — exactness is unaffected
/// because scaling the whole matrix by 2^e scales the determinant by
/// 2^(n·e), never changing the sign (or zero-ness).
inline int exactDetSign(const std::vector<std::vector<Dyadic>>& m) {
    int minExp = 0;
    bool any = false;
    for (const auto& row : m)
        for (const auto& d : row)
            if (!d.mant.isZero()) {
                if (!any) {
                    minExp = d.exp;
                    any = true;
                } else {
                    minExp = std::min(minExp, d.exp);
                }
            }
    std::vector<std::vector<BigInt>> im(m.size());
    for (size_t i = 0; i < m.size(); ++i)
        for (const auto& d : m[i])
            im[i].push_back(d.mant.shl(static_cast<unsigned>(d.exp - minExp)));
    return exactDetSignBareiss(im);
}

/**
 * Exact orientation sign of the simplex (dimension-generic): sign of
 * det[p1−p0 … pd−p0]. Positive = positive orientation. Exact zero =
 * degenerate.
 */
template <int Dim>
inline int orientSign(const SimplexVerts<Dim>& v) {
    // Entries: differences of doubles. Differences are computed
    // EXACTLY in dyadic arithmetic: represent each coordinate as a
    // dyadic and subtract in exact arithmetic.
    std::vector<std::vector<Dyadic>> m(Dim, std::vector<Dyadic>(Dim));
    // Precompute dyadic forms of all coordinates.
    std::array<std::array<Dyadic, Dim>, Dim + 1> pd;
    for (int i = 0; i <= Dim; ++i)
        for (int d = 0; d < Dim; ++d)
            pd[i][d] = Dyadic::fromDouble(v[i][d]);
    for (int col = 0; col < Dim; ++col)
        for (int row = 0; row < Dim; ++row) {
            // exact difference of dyadics — implement via aligned ints
            // Trick: store as mantissa×2^exp pair; subtraction in
            // dyadic requires alignment. We instead return the matrix
            // entry as a single exact dyadic computed by exact bigint
            // subtraction: value = m1·2^e1 − m2·2^e2.
            const Dyadic& a = pd[col + 1][row];
            const Dyadic& b = pd[0][row];
            const int emin = std::min(a.exp, b.exp);
            BigInt ai = a.mant.shl(static_cast<unsigned>(a.exp - emin));
            BigInt bi = b.mant.shl(static_cast<unsigned>(b.exp - emin));
            Dyadic diff;
            diff.mant = ai - bi;
            diff.exp = emin;
            m[row][col] = diff;
        }
    return exactDetSign(m);
}

/**
 * Exact in-sphere sign (dimension-generic): sign of the standard
 * (Dim+2)×(Dim+2) lifted determinant with rows
 * [x_1 .. x_Dim, |x|², 1] for each simplex vertex and finally the
 * query point — translated so the query is the origin, which both
 * improves conditioning and simplifies sign analysis.
 *
 * Returns +1 when the query is strictly inside the circumsphere of a
 * POSITIVELY-ORIENTED simplex, -1 strictly outside, 0 exactly on.
 * The caller is responsible for passing a positively-oriented simplex
 * (the mesh invariant guarantees this).
 */
template <int Dim>
inline int inSphereSign(const SimplexVerts<Dim>& v, const VecD<Dim>& q) {
    // Translate by query point: rows vi − q with lifted column |vi−q|²,
    // plus the final zero row for the query itself. Standard result:
    // sign of this determinant is positive iff q inside, given
    // positive orientation of the simplex.
    constexpr int N = Dim + 2;
    std::vector<std::vector<Dyadic>> m(N, std::vector<Dyadic>(N));
    // Dyadic forms.
    std::array<std::array<Dyadic, Dim>, Dim + 1> pd;
    std::array<Dyadic, Dim> qd;
    for (int d = 0; d < Dim; ++d)
        qd[d] = Dyadic::fromDouble(q[d]);
    // Exact differences vi − q per coordinate.
    std::array<std::array<Dyadic, Dim>, Dim + 1> diff;
    for (int i = 0; i <= Dim; ++i)
        for (int d = 0; d < Dim; ++d) {
            const Dyadic a = Dyadic::fromDouble(v[i][d]);
            const Dyadic& b = qd[d];
            const int emin = std::min(a.exp, b.exp);
            BigInt ai = a.mant.shl(static_cast<unsigned>(a.exp - emin));
            BigInt bi = b.mant.shl(static_cast<unsigned>(b.exp - emin));
            diff[i][d].mant = ai - bi;
            diff[i][d].exp = emin;
        }
    for (int i = 0; i <= Dim; ++i) {
        for (int d = 0; d < Dim; ++d)
            m[i][d] = diff[i][d];
        // lifted column: sum of exact squares — compute as dyadic:
        // each diff² is exact; sum exact. Implement via aligned bigint:
        // collect (mant, exp) squares then sum.
        // Find min exponent among squares: square of mant×2^e has
        // exponent 2e.
        int minExp2 = 0;
        bool anyNZ = false;
        for (int d = 0; d < Dim; ++d)
            if (!diff[i][d].mant.isZero()) {
                const int e2 = 2 * diff[i][d].exp;
                if (!anyNZ) {
                    minExp2 = e2;
                    anyNZ = true;
                } else {
                    minExp2 = std::min(minExp2, e2);
                }
            }
        BigInt sum;
        if (anyNZ)
            for (int d = 0; d < Dim; ++d)
                if (!diff[i][d].mant.isZero()) {
                    BigInt sq = diff[i][d].mant * diff[i][d].mant;
                    sum = sum + sq.shl(static_cast<unsigned>(2 * diff[i][d].exp - minExp2));
                }
        Dyadic lifted;
        lifted.mant = sum;
        lifted.exp = minExp2;
        m[i][Dim] = lifted;
        m[i][Dim + 1] = Dyadic::fromDouble(1.0);
    }
    // Final row: the query point itself — zeros in translated coords,
    // lifted zero, homogeneous 1.
    for (int d = 0; d < Dim + 1; ++d)
        m[Dim + 1][d] = Dyadic(); // zero
    m[Dim + 1][Dim + 1] = Dyadic::fromDouble(1.0);
    // Dimension parity of the lifted in-sphere determinant in this
    // column layout: positive-inside for even Dim, negative-inside for
    // odd Dim — verified by the canonical test battery in both
    // dimensions (centroid inside / far outside / exactly cospherical).
    const int raw = exactDetSign(m);
    return (Dim % 2 == 0) ? raw : -raw;
}

/**
 * Outward-rounded floating-point interval — the filter fast path.
 * Every operation rounds the lower bound down and the upper bound up
 * via std::nextafter, so the true result is always contained —
 * correct by construction, no error analysis needed.
 */
struct Interval {
    double lo = 0.0, hi = 0.0;
    Interval() = default;
    Interval(double v) : lo(v), hi(v) {}
    static Interval around(double center) {
        Interval r;
        r.lo = std::nextafter(center, -HUGE_VAL);
        r.hi = std::nextafter(center, HUGE_VAL);
        return r;
    }
    bool containsZero() const { return lo <= 0.0 && hi >= 0.0; }
    int signCertain() const {
        if (lo > 0.0)
            return 1;
        if (hi < 0.0)
            return -1;
        return 0;
    }
};

inline Interval operator+(const Interval& a, const Interval& b) {
    Interval r;
    r.lo = std::nextafter(a.lo + b.lo, -HUGE_VAL);
    r.hi = std::nextafter(a.hi + b.hi, HUGE_VAL);
    return r;
}
inline Interval operator-(const Interval& a, const Interval& b) {
    Interval r;
    r.lo = std::nextafter(a.lo - b.hi, -HUGE_VAL);
    r.hi = std::nextafter(a.hi - b.lo, HUGE_VAL);
    return r;
}
inline Interval operator*(const Interval& a, const Interval& b) {
    const double p1 = a.lo * b.lo, p2 = a.lo * b.hi;
    const double p3 = a.hi * b.lo, p4 = a.hi * b.hi;
    Interval r;
    r.lo = std::nextafter(std::min(std::min(p1, p2), std::min(p3, p4)), -HUGE_VAL);
    r.hi = std::nextafter(std::max(std::max(p1, p2), std::max(p3, p4)), HUGE_VAL);
    return r;
}

/// Allocation-free determinant of a compile-time-sized interval
/// matrix — cofactor recursion on std::array, fully unrolled by the
/// compiler. The allocation-heavy std::vector version below is kept
/// for the generic fallback path.
template <int N>
inline Interval intervalDetFixed(const std::array<std::array<Interval, N>, N>& m) {
    if constexpr (N == 1) {
        return m[0][0];
    } else if constexpr (N == 2) {
        return m[0][0] * m[1][1] - m[0][1] * m[1][0];
    } else {
        Interval acc;
        for (int col = 0; col < N; ++col) {
            std::array<std::array<Interval, N - 1>, N - 1> sub{};
            for (int i = 1; i < N; ++i) {
                int sc = 0;
                for (int j = 0; j < N; ++j) {
                    if (j == col)
                        continue;
                    sub[i - 1][sc++] = m[i][j];
                }
            }
            Interval term = m[0][col] * intervalDetFixed<N - 1>(sub);
            acc = (col % 2 == 0) ? acc + term : acc - term;
        }
        return acc;
    }
}

/// Determinant of a small dense interval matrix by cofactor
/// expansion — O(n!), fine for the tiny sizes here (n ≤ Dim+2).
inline Interval intervalDet(std::vector<std::vector<Interval>> m) {
    const int n = static_cast<int>(m.size());
    if (n == 1)
        return m[0][0];
    if (n == 2)
        return m[0][0] * m[1][1] - m[0][1] * m[1][0];
    Interval acc;
    for (int col = 0; col < n; ++col) {
        std::vector<std::vector<Interval>> sub(n - 1,
                                               std::vector<Interval>(n - 1));
        for (int i = 1; i < n; ++i) {
            int sc = 0;
            for (int j = 0; j < n; ++j) {
                if (j == col)
                    continue;
                sub[i - 1][sc++] = m[i][j];
            }
        }
        Interval term = m[0][col] * intervalDet(sub);
        acc = (col % 2 == 0) ? acc + term : acc - term;
    }
    return acc;
}

/**
 * Filtered orientation sign: interval arithmetic first, exact bigint
 * only when the interval straddles zero. For generic input the filter
 * virtually always decides; adversarial degenerate input still gets
 * the exact answer.
 */
template <int Dim>
inline int orientSignFiltered(const SimplexVerts<Dim>& v) {
    std::array<std::array<Interval, Dim>, Dim> m{};
    for (int col = 0; col < Dim; ++col)
        for (int row = 0; row < Dim; ++row)
            m[row][col] = Interval::around(v[col + 1][row] - v[0][row]);
    const int certain = intervalDetFixed<Dim>(m).signCertain();
    if (certain != 0)
        return certain;
    return orientSign<Dim>(v);
}

/// Filtered in-sphere sign, same structure. Translation to the query
/// point exactly as in the exact path — the interval contains every
/// rounding error, so no exactness is required of the translation.
template <int Dim>
inline int inSphereSignFiltered(const SimplexVerts<Dim>& v, const VecD<Dim>& q) {
    constexpr int N = Dim + 2;
    std::array<std::array<Interval, N>, N> m{};
    for (int i = 0; i <= Dim; ++i) {
        Interval lift;
        for (int d = 0; d < Dim; ++d) {
            const Interval diff = Interval::around(v[i][d] - q[d]);
            m[i][d] = diff;
            lift = lift + diff * diff;
        }
        m[i][Dim] = lift;
        m[i][Dim + 1] = Interval(1.0);
    }
    for (int d = 0; d < Dim + 1; ++d)
        m[Dim + 1][d] = Interval(0.0);
    m[Dim + 1][Dim + 1] = Interval(1.0);
    const int certain = intervalDetFixed<N>(m).signCertain();
    const int parity = (Dim % 2 == 0) ? 1 : -1;
    if (certain != 0)
        return certain * parity;
    return inSphereSign<Dim>(v, q);
}

} // namespace tether::mesh::exact
