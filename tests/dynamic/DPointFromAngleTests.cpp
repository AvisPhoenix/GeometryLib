#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DPointFromAngle.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DSimpleNumber.hpp>
#include <GeometryLib/2-M/dynamic/DPlane.hpp>
#include <GeometryLib/dynamic/DVector.hpp>
#include <cmath>

using namespace GeometryLib;

TEST(DPointFromAngleTests, InitialEvaluation2D_RawAngle) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    double angle = 90.0;

    DPointFromAngle<double, 2> P(&A, &B, &angle, true);
    EXPECT_TRUE(P.exists());
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 2.0, 1e-9);
}

TEST(DPointFromAngleTests, InitialEvaluation2D_DynAngle) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    DSimpleNumber<double> dynAngle(M_PI / 2.0);

    DPointFromAngle<double, 2> P(&A, &B, &dynAngle, false);
    EXPECT_TRUE(P.exists());
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 2.0, 1e-9);
}

TEST(DPointFromAngleTests, UpdateOnPivotMove) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    double angle = 90.0;

    DPointFromAngle<double, 2> P(&A, &B, &angle, true);
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 2.0, 1e-9);

    A.setPosition(Vector<double, 2>{1.0, 1.0});
    // Now B - A = (2, 0) - (1, 1) = (1, -1), r = sqrt(2)
    // u1 = (1/sqrt(2), -1/sqrt(2)), u2 = (1/sqrt(2), 1/sqrt(2))
    // rotated +90 deg: P = A + r*u2 = (1, 1) + (1, 1) = (2, 2)
    EXPECT_TRUE(P.exists());
    EXPECT_NEAR(P[0], 2.0, 1e-9);
    EXPECT_NEAR(P[1], 2.0, 1e-9);
}

TEST(DPointFromAngleTests, UpdateOnReferenceMove) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    double angle = 90.0;

    DPointFromAngle<double, 2> P(&A, &B, &angle, true);

    B.setPosition(Vector<double, 2>{4.0, 0.0});
    EXPECT_TRUE(P.exists());
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 4.0, 1e-9);
}

TEST(DPointFromAngleTests, UpdateOnAngleChange) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    DSimpleNumber<double> dynAngle(0.0);

    DPointFromAngle<double, 2> P(&A, &B, &dynAngle, true);
    EXPECT_NEAR(P[0], 2.0, 1e-9);
    EXPECT_NEAR(P[1], 0.0, 1e-9);

    dynAngle.setValue(180.0);
    P.update();
    EXPECT_TRUE(P.exists());
    EXPECT_NEAR(P[0], -2.0, 1e-9);
    EXPECT_NEAR(P[1], 0.0, 1e-9);
}

TEST(DPointFromAngleTests, DegreesFlagChange) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    double angle = M_PI; // in radians

    DPointFromAngle<double, 2> P(&A, &B, &angle, false);
    EXPECT_NEAR(P[0], -2.0, 1e-9);
    EXPECT_NEAR(P[1], 0.0, 1e-9);
    EXPECT_FALSE(P.isInDegrees());

    angle = 180.0;
    P.setInDegrees(true);
    EXPECT_TRUE(P.isInDegrees());
    EXPECT_NEAR(P[0], -2.0, 1e-9);
    EXPECT_NEAR(P[1], 0.0, 1e-9);
}

TEST(DPointFromAngleTests, DegenerateCollapseAndRecovery) {
    Point<double, 2> A{1.0, 1.0};
    Point<double, 2> B{3.0, 1.0};
    double angle = 90.0;

    DPointFromAngle<double, 2> P(&A, &B, &angle, true);
    EXPECT_TRUE(P.exists());

    // Move B onto A
    B.setPosition(A);
    EXPECT_FALSE(P.exists());

    // Move B away from A
    B.setPosition(Vector<double, 2>{1.0, 3.0});
    EXPECT_TRUE(P.exists());
    // B - A = (0, 2), u1 = (0, 1), u2 = (-1, 0)
    // +90 deg: P = A + 2*u2 = (1, 1) + (-2, 0) = (-1, 1)
    EXPECT_NEAR(P[0], -1.0, 1e-9);
    EXPECT_NEAR(P[1], 1.0, 1e-9);
}

TEST(DPointFromAngleTests, ParentDisappearance) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    double angle = 90.0;

    DPointFromAngle<double, 2> P(&A, &B, &angle, true);
    EXPECT_TRUE(P.exists());

    A.setExists(false);
    P.update();
    EXPECT_FALSE(P.exists());

    A.setExists(true);
    P.update();
    EXPECT_TRUE(P.exists());
}

TEST(DPointFromAngleTests, NullPointersThrow) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{2.0, 0.0};
    double angle = 90.0;
    DSimpleNumber<double> dynAngle(90.0);

    EXPECT_THROW((DPointFromAngle<double, 2>(nullptr, &B, &angle)), std::invalid_argument);
    EXPECT_THROW((DPointFromAngle<double, 2>(&A, nullptr, &angle)), std::invalid_argument);
    EXPECT_THROW((DPointFromAngle<double, 2>(&A, &B, static_cast<double*>(nullptr))), std::invalid_argument);
    EXPECT_THROW((DPointFromAngle<double, 2>(&A, &B, static_cast<DNumber<double>*>(nullptr))), std::invalid_argument);
}

TEST(DPointFromAngleTests, 3D_PlaneEvaluation) {
    Point<double, 3> planeOrigin{0.0, 0.0, 0.0};
    DVector<double, 3> e1{1.0, 0.0, 0.0};
    DVector<double, 3> e2{0.0, 1.0, 0.0};
    DPlane<double, 3> plane(&planeOrigin, &e1, &e2);

    Point<double, 3> A{0.0, 0.0, 0.0};
    Point<double, 3> B{3.0, 0.0, 0.0};
    DSimpleNumber<double> dynAngle(90.0);

    DPointFromAngle<double, 3> P(&A, &B, &plane, &dynAngle, true);
    EXPECT_TRUE(P.exists());
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 3.0, 1e-9);
    EXPECT_NEAR(P[2], 0.0, 1e-9);

    // Update angle to 180 degrees
    dynAngle.setValue(180.0);
    P.update();
    EXPECT_TRUE(P.exists());
    EXPECT_NEAR(P[0], -3.0, 1e-9);
    EXPECT_NEAR(P[1], 0.0, 1e-9);
    EXPECT_NEAR(P[2], 0.0, 1e-9);
}

TEST(DPointFromAngleTests, 3D_OffPlaneCollapseAndRecovery) {
    Point<double, 3> planeOrigin{0.0, 0.0, 0.0};
    DVector<double, 3> e1{1.0, 0.0, 0.0};
    DVector<double, 3> e2{0.0, 1.0, 0.0};
    DPlane<double, 3> plane(&planeOrigin, &e1, &e2);

    Point<double, 3> A{0.0, 0.0, 0.0};
    Point<double, 3> B{3.0, 0.0, 0.0};
    double angle = 90.0;

    DPointFromAngle<double, 3> P(&A, &B, &plane, &angle, true);
    EXPECT_TRUE(P.exists());

    // Move A off plane (z != 0)
    A.setPosition(Vector<double, 3>{0.0, 0.0, 5.0});
    EXPECT_FALSE(P.exists());

    // Move A back to plane
    A.setPosition(Vector<double, 3>{0.0, 0.0, 0.0});
    EXPECT_TRUE(P.exists());
}

TEST(DPointFromAngleTests, 3D_DegeneratePlaneCollapse) {
    Point<double, 3> planeOrigin{0.0, 0.0, 0.0};
    DVector<double, 3> e1{1.0, 0.0, 0.0};
    DVector<double, 3> e2{0.0, 1.0, 0.0};
    DPlane<double, 3> plane(&planeOrigin, &e1, &e2);

    Point<double, 3> A{0.0, 0.0, 0.0};
    Point<double, 3> B{3.0, 0.0, 0.0};
    double angle = 90.0;

    DPointFromAngle<double, 3> P(&A, &B, &plane, &angle, true);
    EXPECT_TRUE(P.exists());

    // Make plane degenerate by setting e2 parallel to e1
    e2[0] = 1.0;
    e2[1] = 0.0;
    plane.update();
    EXPECT_FALSE(plane.exists());

    P.update();
    EXPECT_FALSE(P.exists());
}
