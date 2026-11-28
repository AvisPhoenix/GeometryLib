#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DAngle.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <cmath>

using namespace GeometryLib;

TEST(DAngleTests, InitialValue) {
    Point<double, 2> A{1.0, 0.0};
    Point<double, 2> B{0.0, 0.0};
    Point<double, 2> C{0.0, 1.0};

    DAngle<double, 2> ang(&A, &B, &C);
    EXPECT_TRUE(ang.exists());
    EXPECT_NEAR(ang.getValue(), M_PI / 2.0, 1e-9);
}

TEST(DAngleTests, ReflexAngle2D) {
    Point<double, 2> A{1.0, 0.0};
    Point<double, 2> B{0.0, 0.0};
    Point<double, 2> C{0.0, -1.0};

    DAngle<double, 2> ang(&A, &B, &C);
    EXPECT_TRUE(ang.exists());
    EXPECT_NEAR(ang.getValue(), 3.0 * M_PI / 2.0, 1e-9);

    ang.inGrad = true;
    ang.update();
    EXPECT_NEAR(ang.getValue(), 270.0, 1e-9);
}

TEST(DAngleTests, NullPointerThrows) {
    Point<double, 2> A{0.0, 1.0};
    Point<double, 2> B{0.0, 0.0};

    EXPECT_THROW((DAngle<double, 2>(nullptr, &B, &A)), std::invalid_argument);
    EXPECT_THROW((DAngle<double, 2>(&A, nullptr, &B)), std::invalid_argument);
    EXPECT_THROW((DAngle<double, 2>(&A, &B, nullptr)), std::invalid_argument);
}

TEST(DAngleTests, UpdateAfterMove) {
    Point<double, 2> A{1.0, 0.0};
    Point<double, 2> B{0.0, 0.0};
    Point<double, 2> C{0.0, 1.0};

    DAngle<double, 2> ang(&A, &B, &C);
    EXPECT_NEAR(ang.getValue(), M_PI / 2.0, 1e-9);

    A[0] = 0.0;
    A[1] = -1.0;
    ang.update();

    EXPECT_TRUE(ang.exists());
    EXPECT_NEAR(ang.getValue(), M_PI, 1e-9);
}

TEST(DAngleTests, DegenerateAfterMove) {
    Point<double, 2> A{0.0, 1.0};
    Point<double, 2> B{0.0, 0.0};
    Point<double, 2> C{1.0, 0.0};

    DAngle<double, 2> ang(&A, &B, &C);
    EXPECT_TRUE(ang.exists());

    A[0] = 0.0;
    A[1] = 0.0;
    ang.update();
    EXPECT_FALSE(ang.exists());
}

TEST(DAngleTests, RecoveryAfterMove) {
    Point<double, 2> A{0.0, 0.0};
    Point<double, 2> B{0.0, 0.0};
    Point<double, 2> C{0.0, 1.0};

    DAngle<double, 2> ang(&A, &B, &C);
    EXPECT_FALSE(ang.exists());

    A[0] = 1.0;
    A[1] = 0.0;
    ang.update();
    EXPECT_TRUE(ang.exists());
    EXPECT_NEAR(ang.getValue(), M_PI / 2.0, 1e-9);
}

TEST(DAngleTests, DependencyNonExistence) {
    Point<double, 2> A{0.0, 1.0};
    Point<double, 2> B{0.0, 0.0};
    Point<double, 2> C{1.0, 0.0};

    DAngle<double, 2> ang(&A, &B, &C);
    EXPECT_TRUE(ang.exists());

    struct DynamicObjProxy : public DynamicObj {
        void setExists(bool e) { exists_ = e; }
        void update() override {}
    };

    static_cast<DynamicObjProxy*>(static_cast<DynamicObj*>(&A))->setExists(false);
    ang.update();
    EXPECT_FALSE(ang.exists());

    static_cast<DynamicObjProxy*>(static_cast<DynamicObj*>(&A))->setExists(true);
    ang.update();
    EXPECT_TRUE(ang.exists());
}

TEST(DAngleTests, WithOrientation) {
    Point<double, 3> A{1.0, 0.0, 0.0};
    Point<double, 3> B{0.0, 0.0, 0.0};
    Point<double, 3> C{0.0, -1.0, 0.0};
    Point<double, 3> normal{0.0, 1.0, 0.0};

    DAngle<double, 3> ang(&A, &B, &C);
    EXPECT_NEAR(ang.getValue(), M_PI / 2.0, 1e-9);

    ang.setNormalVector(&normal);
    EXPECT_TRUE(ang.exists());
    EXPECT_NEAR(ang.getValue(), 3.0 * M_PI / 2.0, 1e-9);
}

TEST(DAngleTests, GradMode) {
    Point<double, 2> A{1.0, 0.0};
    Point<double, 2> B{0.0, 0.0};
    Point<double, 2> C{0.0, 1.0};

    DAngle<double, 2> ang(&A, &B, &C);
    ang.inGrad = true;
    ang.update();

    EXPECT_TRUE(ang.exists());
    EXPECT_NEAR(ang.getValue(), 90.0, 1e-9);
}

TEST(DAngleTests, SetNormalVectorTriggersUpdate) {
    Point<double, 3> A{1.0, 0.0, 0.0};
    Point<double, 3> B{0.0, 0.0, 0.0};
    Point<double, 3> C{0.0, -1.0, 0.0};
    Point<double, 3> normal{0.0, 1.0, 0.0};

    DAngle<double, 3> ang(&A, &B, &C);
    EXPECT_NEAR(ang.getValue(), M_PI / 2.0, 1e-9);

    ang.setNormalVector(&normal);
    EXPECT_NEAR(ang.getValue(), 3.0 * M_PI / 2.0, 1e-9);

    ang.setNormalVector(nullptr);
    EXPECT_NEAR(ang.getValue(), M_PI / 2.0, 1e-9);
}
