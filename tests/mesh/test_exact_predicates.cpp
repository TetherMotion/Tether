// Unit tests for the exact geometric predicates: bigint arithmetic,
// orientation and in-sphere signs in canonical and adversarial
// floating-point configurations, filter consistency, dimension parity.
#include <gtest/gtest.h>

#include "mesh/ExactPredicates.hpp"

#include <random>

using namespace tether::mesh;
using namespace tether::mesh::exact;

TEST(ExactBigInt, ArithmeticRoundTrips) {
    for (int64_t a : {int64_t{3}, int64_t{17}, int64_t{123456789012345}}) {
        for (int64_t b : {int64_t{1}, int64_t{3}, int64_t{987654321}, int64_t{7}}) {
            const BigInt A(a), B(b);
            EXPECT_TRUE(((A * B).divExact(B) - A).isZero());
            EXPECT_TRUE(((A * B).divExact(A) - B).isZero());
            EXPECT_TRUE((A + B - B - A).isZero());
        }
    }
    // Signs.
    const BigInt A(-123456789012345), B(987654321);
    const BigInt C = A * B;
    EXPECT_EQ(C.sign(), -1);
    EXPECT_TRUE((C.divExact(B) - A).isZero());
    EXPECT_TRUE((C.divExact(A) - B).isZero());
    // Shifts: x·2^k == shl(k).
    EXPECT_TRUE((BigInt(5).shl(4) - BigInt(80)).isZero());
    EXPECT_TRUE((BigInt(1).shl(130).divExact(BigInt(1).shl(65)) - BigInt(1).shl(65)).isZero());
}

TEST(ExactPredicates, OrientCanonicalAndDegenerate2D) {
    EXPECT_EQ(orientSign<2>({VecD<2>(0, 0), VecD<2>(1, 0), VecD<2>(0, 1)}), 1);
    EXPECT_EQ(orientSign<2>({VecD<2>(0, 0), VecD<2>(0, 1), VecD<2>(1, 0)}), -1);
    EXPECT_EQ(orientSign<2>({VecD<2>(0, 0), VecD<2>(1, 1), VecD<2>(2, 2)}), 0);
}

TEST(ExactPredicates, OrientAdversarialUlp) {
    const double x = 0.5;
    const double y = std::nextafter(x, 1.0);
    // Exactly collinear despite ulp-scale magnitudes.
    EXPECT_EQ(orientSign<2>({VecD<2>(0, 0), VecD<2>(x, x), VecD<2>(y, y)}), 0);
    // Off-diagonal: det = x²−y² < 0 exactly.
    EXPECT_EQ(orientSign<2>({VecD<2>(0, 0), VecD<2>(x, y), VecD<2>(y, x)}), -1);
}

TEST(ExactPredicates, InSphereCanonical2D) {
    const SimplexVerts<2> tri{VecD<2>(0, 0), VecD<2>(1, 0), VecD<2>(0, 1)};
    EXPECT_EQ(inSphereSign<2>(tri, VecD<2>(0.25, 0.25)), 1);
    EXPECT_EQ(inSphereSign<2>(tri, VecD<2>(5.0, 5.0)), -1);
    // Exactly cocircular: corner of the unit square opposite.
    EXPECT_EQ(inSphereSign<2>(tri, VecD<2>(1.0, 1.0)), 0);
}

TEST(ExactPredicates, InSphereAdversarialDyadic) {
    // Unit-circle cardinal points — exactly cospherical in binary FP.
    const SimplexVerts<2> tri{VecD<2>(1, 0), VecD<2>(0, 1), VecD<2>(-1, 0)};
    ASSERT_EQ(orientSign<2>(tri), 1);
    EXPECT_EQ(inSphereSign<2>(tri, VecD<2>(0, -1)), 0);
    const double qi = std::nextafter(-1.0, 0.0);
    EXPECT_EQ(inSphereSign<2>(tri, VecD<2>(0, qi)), 1);
    const double qo = std::nextafter(-1.0, -2.0);
    EXPECT_EQ(inSphereSign<2>(tri, VecD<2>(0, qo)), -1);
}

TEST(ExactPredicates, InSphereDimensionParity3D) {
    const SimplexVerts<3> tet{VecD<3>(0, 0, 0), VecD<3>(1, 0, 0),
                              VecD<3>(0, 1, 0), VecD<3>(0, 0, 1)};
    ASSERT_EQ(orientSign<3>(tet), 1);
    EXPECT_EQ(inSphereSign<3>(tet, VecD<3>(0.2, 0.2, 0.2)), 1);
    EXPECT_EQ(inSphereSign<3>(tet, VecD<3>(5, 5, 5)), -1);
    // (1,1,1) lies exactly on the sphere through the tet vertices.
    EXPECT_EQ(inSphereSign<3>(tet, VecD<3>(1, 1, 1)), 0);
}

TEST(ExactPredicates, FilterConsistentWithExact) {
    std::mt19937_64 rng(42);
    std::uniform_real_distribution<double> unif(-1.0, 1.0);
    for (int t = 0; t < 2000; ++t) {
        SimplexVerts<2> tr;
        for (auto& p : tr)
            p = VecD<2>(unif(rng), unif(rng));
        const VecD<2> q(unif(rng), unif(rng));
        EXPECT_EQ(inSphereSignFiltered<2>(tr, q), inSphereSign<2>(tr, q));
        EXPECT_EQ(orientSignFiltered<2>(tr), orientSign<2>(tr));
    }
}

TEST(ExactPredicates, FilterHandlesDyadicDegeneracyExactly) {
    for (int bits = 1; bits < 20; ++bits) {
        const double s = std::ldexp(1.0, -bits);
        const SimplexVerts<2> tr{VecD<2>(s, 0), VecD<2>(0, s), VecD<2>(-s, 0)};
        ASSERT_EQ(orientSignFiltered<2>(tr), 1);
        EXPECT_EQ(inSphereSignFiltered<2>(tr, VecD<2>(0, -s)), 0);
    }
}
