/**
 * @file LeastSquaresBSplineFitter.cpp
 * @brief LSQ clamped B-spline fitting (numerics unchanged from the original
 *        PathRecompressor implementation)
 */

#include "tether/motion_planner/geometry/recompress/LeastSquaresBSplineFitter.hpp"
#include "tether/motion_planner/geometry/recompress/detail/NurbsBasis.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <vector>

namespace tether::motion::recompress {

namespace {

using detail::basisFunctions;
using detail::findSpan;
using detail::kTol;

struct LSQFit {
    bool ok = false;
    std::vector<RVec> cps;
    std::vector<double> knots;
};

/**
 * Build a clamped knot vector distributed over the sample parameters by
 * data density (Piegl & Tiller eq. 9.68–9.69). Interior knots are
 * deduplicated to strictly increasing values — when ncp is large
 * relative to the sample count the raw formula can emit a knot equal
 * to an existing one (multiplicity > degree+1 → 0/0 basis values).
 * Returns the knot vector; `ncpUsed` gives the adjusted control-point
 * count matching it.
 */
std::vector<double> lsqKnots(const std::vector<double>& params,
                             int degree, int ncp, int& ncpUsed) {
    const int m = static_cast<int>(params.size()) - 1; // samples 0..m
    const int n = ncp - 1;                             // cps 0..n
    const double d = static_cast<double>(m + 1) / (n - degree + 1);
    std::vector<double> interior;
    interior.reserve(n - degree);
    const double eps = 1e-12;
    for (int j = 1; j <= n - degree; ++j) {
        const double jd = j * d;
        int i = static_cast<int>(jd);
        const double alpha = jd - i;
        i = std::clamp(i, 1, m);
        const double k = (1.0 - alpha) * params[i - 1] + alpha * params[i];
        if (k <= eps || k >= 1.0 - eps) continue;
        if (!interior.empty() && k <= interior.back() + eps) continue;
        interior.push_back(k);
    }
    ncpUsed = degree + 1 + static_cast<int>(interior.size());
    std::vector<double> knots(ncpUsed + degree + 1, 0.0);
    for (int i = 0; i <= degree; ++i)
        knots[knots.size() - 1 - i] = 1.0;
    std::copy(interior.begin(), interior.end(), knots.begin() + degree + 1);
    return knots;
}

/**
 * Solve min over interior CPs of Σ_s |r_s − Σ_j N_j(t_s)·P_j|² where
 * r_s = Q_s − N_0(t_s)·Q_0 − N_n(t_s)·Q_m (endpoint contributions are
 * pinned and folded into the RHS). Dense Gaussian elimination with
 * partial pivoting — ncp ≤ maxControlPoints (small).
 */
LSQFit fitLeastSquares(const std::vector<RVec>& pts,
                       const std::vector<double>& params,
                       int degree, int ncp) {
    LSQFit fit;
    fit.knots = lsqKnots(params, degree, ncp, ncp);
    const int nint = ncp - 2;
    const int dim = static_cast<int>(pts.front().dim());

    // Augmented normal-equation matrix: [nint x nint | dim RHS columns]
    std::vector<std::vector<double>> A(
        nint, std::vector<double>(nint + dim, 0.0));

    double N[8];
    for (std::size_t s = 0; s < pts.size(); ++s) {
        const int span = findSpan(fit.knots, degree, params[s], ncp);
        basisFunctions(span, params[s], degree, fit.knots, N);
        // Fold pinned endpoint contributions into the residual.
        RVec r = pts[s];
        for (int j = 0; j <= degree; ++j) {
            const int col = span - degree + j;
            if (col == 0) r -= N[j] * pts.front();
            else if (col == ncp - 1) r -= N[j] * pts.back();
        }
        for (int j = 0; j <= degree; ++j) {
            const int colA = span - degree + j;
            if (colA < 1 || colA > nint) continue;
            for (int k = j; k <= degree; ++k) {
                const int colB = span - degree + k;
                if (colB < 1 || colB > nint) continue;
                A[colA - 1][colB - 1] += N[j] * N[k];
            }
            for (int dd = 0; dd < dim; ++dd)
                A[colA - 1][nint + dd] += N[j] * r[dd];
        }
    }
    // Mirror the accumulated upper triangle — SPD normal equations.
    for (int a = 0; a < nint; ++a)
        for (int b = a + 1; b < nint; ++b)
            A[b][a] = A[a][b];

    // Gaussian elimination with partial pivoting on the augmented matrix.
    for (int k = 0; k < nint; ++k) {
        int piv = k;
        for (int i = k + 1; i < nint; ++i)
            if (std::abs(A[i][k]) > std::abs(A[piv][k])) piv = i;
        if (piv != k) std::swap(A[k], A[piv]);
        if (std::abs(A[k][k]) < 1e-12) return fit; // singular → caller retries/splits
        for (int i = k + 1; i < nint; ++i) {
            const double f = A[i][k] / A[k][k];
            for (int j = k; j < nint + dim; ++j) A[i][j] -= f * A[k][j];
        }
    }

    std::vector<std::vector<double>> sol(
        dim, std::vector<double>(nint, 0.0));
    for (int dd = 0; dd < dim; ++dd) {
        for (int i = nint - 1; i >= 0; --i) {
            double sum = A[i][nint + dd];
            for (int j = i + 1; j < nint; ++j)
                sum -= A[i][j] * sol[dd][j];
            sol[dd][i] = sum / A[i][i];
        }
    }
    fit.cps.resize(ncp);
    fit.cps.front() = pts.front();
    fit.cps.back() = pts.back();
    for (int i = 1; i <= nint; ++i) {
        RVec p = pts.front();
        for (int dd = 0; dd < dim; ++dd) p[dd] = sol[dd][i - 1];
        fit.cps[i] = p;
    }
    fit.ok = true;
    return fit;
}

} // namespace

FitOutcome LeastSquaresBSplineFitter::tryFit(
    const SpanInput& span, double tolerance,
    const HausdorffCertifier& certifier) const {
    FitOutcome out;
    const std::size_t degree = static_cast<std::size_t>(cfg_.degree);
    const std::size_t nVerts = span.vertices.size();
    if (nVerts < degree + 2) {
        out.declineReason = "underconstrained";
        out.splitHint = nVerts > 2 ? nVerts / 2 : 0;
        return out;
    }

    const std::size_t maxCp = cfg_.maxControlPoints;
    std::size_t ncp = cfg_.initialControlPoints > 0
                          ? std::min(cfg_.initialControlPoints, maxCp)
                          : std::min<std::size_t>(
                                maxCp, std::max<std::size_t>(degree + 5, 8));

    CertificationResult cert;
    while (ncp <= maxCp && ncp <= nVerts + degree) {
        const int ncpInt = static_cast<int>(ncp);
        if (ncpInt < cfg_.degree + 1) break;
        const LSQFit fit = fitLeastSquares(span.vertices, span.chordParams,
                                           cfg_.degree, ncpInt);
        if (!fit.ok) {
            out.declineReason = "singular";
            break;
        }
        try {
            NurbsCurve candidate(fit.cps,
                                 std::vector<double>(fit.cps.size(), 1.0),
                                 fit.knots, cfg_.degree);
            cert = certifier.certify(candidate, span.vertices, span.chordParams,
                                     tolerance);
            if (cert.ok) {
                out.pieces.push_back(std::move(candidate));
                out.success = true;
                out.certifiedDeviation = cert.deviation;
                return out;
            }
        } catch (const std::exception&) {
            out.declineReason = "degenerate-candidate";
            break; // degenerate candidate — split instead
        }
        if (ncp == maxCp) break;
        ncp = std::min(maxCp, ncp * 2);
    }

    if (out.declineReason.empty()) out.declineReason = "not-certifiable";
    out.splitHint = cert.splitHint;
    return out;
}

} // namespace tether::motion::recompress
