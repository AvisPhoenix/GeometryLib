#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DynamicPool.hpp>
#include <GeometryLib/dynamic/DynamicHandle.hpp>
#include <GeometryLib/dynamic/DynamicRef.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <string>
#include <vector>

using namespace GeometryLib;

namespace {

    class TestCanvas {
    public:
        std::vector<std::string> drawLogs;
        void record(const std::string& msg) {
            drawLogs.push_back(msg);
        }
    };

    class DrawableLine : public DLine<double, 2> {
    public:
        static int aliveCount;

        DrawableLine(Point<double, 2>* p1, Point<double, 2>* p2, std::string color, float strokeWidth = 1.0f)
            : LinearObj<double, 2>(*p1, *p2),
              DLine<double, 2>(p1, p2),
              color_(std::move(color)),
              strokeWidth_(strokeWidth)
        {
            ++aliveCount;
        }

        ~DrawableLine() override {
            --aliveCount;
        }

        void draw(TestCanvas& canvas) const {
            if (this->exists()) {
                canvas.record("Drawing line [" + color_ + "] with stroke " + std::to_string(strokeWidth_));
            }
        }

        const std::string& color() const noexcept { return color_; }
        void setColor(std::string color) { color_ = std::move(color); }
        float strokeWidth() const noexcept { return strokeWidth_; }

    private:
        std::string color_;
        float strokeWidth_;
    };

    int DrawableLine::aliveCount = 0;

    class AnotherSubclass : public DynamicObj {
    public:
        static int aliveCount;

        AnotherSubclass() {
            ++aliveCount;
        }

        ~AnotherSubclass() override {
            --aliveCount;
        }

        void update() override {}
    };

    int AnotherSubclass::aliveCount = 0;

} // anonymous namespace

TEST(DynamicPoolTest, TEST_DP_01_AllocationAndHandleValidity) {
    DynamicPool pool;
    EXPECT_EQ(pool.activeCount(), 0u);

    auto h1 = pool.create<Point<double, 2>>(1.0, 2.0);
    auto h2 = pool.create<Point<double, 2>>(3.0, 4.0);

    EXPECT_FALSE(h1.isNull());
    EXPECT_FALSE(h2.isNull());
    EXPECT_NE(h1, h2);
    EXPECT_EQ(h1.generation(), 1u);
    EXPECT_EQ(h2.generation(), 1u);

    EXPECT_TRUE(pool.isValid(h1));
    EXPECT_TRUE(pool.isValid(h2));
    EXPECT_EQ(pool.activeCount(), 2u);

    Point<double, 2>* p1 = pool.get(h1);
    Point<double, 2>* p2 = pool.get(h2);
    ASSERT_NE(p1, nullptr);
    ASSERT_NE(p2, nullptr);
    EXPECT_DOUBLE_EQ((*p1)[0], 1.0);
    EXPECT_DOUBLE_EQ((*p1)[1], 2.0);

    auto refOpt = pool.getRef(h1);
    ASSERT_TRUE(refOpt.has_value());
    EXPECT_DOUBLE_EQ(refOpt->get()[0], 1.0);
}

TEST(DynamicPoolTest, TEST_DP_02_DeletionAndStaleRejection) {
    DynamicPool pool;
    auto h1 = pool.create<Point<double, 2>>(0.0, 0.0);
    EXPECT_TRUE(pool.isValid(h1));

    bool destroyed = pool.destroy(h1);
    EXPECT_TRUE(destroyed);
    EXPECT_EQ(pool.activeCount(), 0u);

    EXPECT_FALSE(pool.isValid(h1));
    EXPECT_EQ(pool.get(h1), nullptr);
    EXPECT_FALSE(pool.getRef(h1).has_value());

    // Second destroy call should return false
    EXPECT_FALSE(pool.destroy(h1));
}

TEST(DynamicPoolTest, TEST_DP_03_SlotRecyclingAndGenerationBumping) {
    DynamicPool pool;
    auto h1 = pool.create<Point<double, 2>>(1.0, 1.0);
    uint32_t idx1 = h1.index();
    uint32_t gen1 = h1.generation();
    EXPECT_EQ(gen1, 1u);

    pool.destroy(h1);
    EXPECT_FALSE(pool.isValid(h1));

    // Allocate next object: should reuse the slot but with bumped generation
    auto h2 = pool.create<Point<double, 2>>(2.0, 2.0);
    EXPECT_EQ(h2.index(), idx1);
    EXPECT_EQ(h2.generation(), 2u);

    EXPECT_FALSE(pool.isValid(h1));
    EXPECT_TRUE(pool.isValid(h2));
    EXPECT_EQ(pool.get(h1), nullptr);
    EXPECT_NE(pool.get(h2), nullptr);
}

TEST(DynamicPoolTest, TEST_DP_04_ABAPrevention) {
    DynamicPool pool;
    std::vector<DynamicHandle<Point<double, 2>>> oldHandles;

    for (int i = 0; i < 50; ++i) {
        auto h = pool.create<Point<double, 2>>(static_cast<double>(i), 0.0);
        oldHandles.push_back(h);
        pool.destroy(h);
    }

    auto activeHandle = pool.create<Point<double, 2>>(999.0, 999.0);
    EXPECT_TRUE(pool.isValid(activeHandle));

    // All old handles must be invalid even if they share the same slot index
    for (const auto& oldH : oldHandles) {
        EXPECT_FALSE(pool.isValid(oldH));
        EXPECT_EQ(pool.get(oldH), nullptr);
    }
}

TEST(DynamicPoolTest, TEST_DP_05_SubclassCreationAndCustomDraw) {
    DynamicPool pool;
    DrawableLine::aliveCount = 0;

    auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
    auto p2 = pool.create<Point<double, 2>>(10.0, 0.0);

    // Create custom subclass with draw() in the pool
    auto lineHandle = pool.create<DrawableLine>(pool.get(p1), pool.get(p2), "navy", 3.5f);
    EXPECT_TRUE(pool.isValid(lineHandle));
    EXPECT_EQ(DrawableLine::aliveCount, 1);

    DrawableLine* linePtr = pool.get(lineHandle);
    ASSERT_NE(linePtr, nullptr);
    EXPECT_EQ(linePtr->color(), "navy");
    EXPECT_FLOAT_EQ(linePtr->strokeWidth(), 3.5f);

    TestCanvas canvas;
    linePtr->draw(canvas);
    ASSERT_EQ(canvas.drawLogs.size(), 1u);
    EXPECT_NE(canvas.drawLogs[0].find("navy"), std::string::npos);

    pool.destroy(lineHandle);
    EXPECT_EQ(DrawableLine::aliveCount, 0);
    EXPECT_FALSE(pool.isValid(lineHandle));
}

TEST(DynamicPoolTest, TEST_DP_06_SubclassUpcastAndDowncast) {
    DynamicPool pool;
    auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
    auto p2 = pool.create<Point<double, 2>>(5.0, 5.0);

    auto lineHandle = pool.create<DrawableLine>(pool.get(p1), pool.get(p2), "crimson", 1.5f);

    // Implicit upcasting
    DynamicHandle<DLine<double, 2>> baseLineHandle = lineHandle;
    DynamicHandle<DynamicObj> objHandle = lineHandle;

    EXPECT_EQ(objHandle.index(), lineHandle.index());
    EXPECT_EQ(objHandle.generation(), lineHandle.generation());

    // Safe dynamic retrieval via base handle
    DrawableLine* retrieved = pool.get<DrawableLine>(objHandle);
    ASSERT_NE(retrieved, nullptr);
    EXPECT_EQ(retrieved->color(), "crimson");

    // Invalid downcast to AnotherSubclass safely returns nullptr
    AnotherSubclass* invalidCast = pool.get<AnotherSubclass>(objHandle);
    EXPECT_EQ(invalidCast, nullptr);
}

TEST(DynamicPoolTest, TEST_DP_07_SubclassCleanRemovalAndDestructor) {
    DynamicPool pool;
    DrawableLine::aliveCount = 0;
    AnotherSubclass::aliveCount = 0;

    auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
    auto p2 = pool.create<Point<double, 2>>(1.0, 1.0);

    auto hLine = pool.create<DrawableLine>(pool.get(p1), pool.get(p2), "gold");
    auto hAnother = pool.create<AnotherSubclass>();

    EXPECT_EQ(DrawableLine::aliveCount, 1);
    EXPECT_EQ(AnotherSubclass::aliveCount, 1);
    EXPECT_EQ(pool.activeCount(), 4u);

    // Destroy subclass via base handle
    DynamicHandle<DynamicObj> objHandle = hLine;
    EXPECT_TRUE(pool.destroy(objHandle));
    EXPECT_EQ(DrawableLine::aliveCount, 0);
    EXPECT_FALSE(pool.isValid(hLine));

    // Destroy another subclass
    EXPECT_TRUE(pool.destroy(hAnother));
    EXPECT_EQ(AnotherSubclass::aliveCount, 0);
    EXPECT_FALSE(pool.isValid(hAnother));
}

TEST(DynamicPoolTest, TEST_DP_08_SmartWrapperSafety) {
    DynamicPool pool;
    auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
    auto p2 = pool.create<Point<double, 2>>(2.0, 2.0);

    auto lineHandle = pool.create<DrawableLine>(pool.get(p1), pool.get(p2), "teal", 2.0f);
    DynamicRef<DrawableLine> lineRef(&pool, lineHandle);

    EXPECT_TRUE(lineRef.isAlive());
    EXPECT_TRUE(static_cast<bool>(lineRef));
    EXPECT_EQ(lineRef->color(), "teal");
    EXPECT_FLOAT_EQ((*lineRef).strokeWidth(), 2.0f);

    TestCanvas canvas;
    lineRef->draw(canvas);
    EXPECT_EQ(canvas.drawLogs.size(), 1u);

    // Destroy the object
    pool.destroy(lineHandle);

    EXPECT_FALSE(lineRef.isAlive());
    EXPECT_FALSE(static_cast<bool>(lineRef));
    EXPECT_EQ(lineRef.get(), nullptr);

    // Dereference attempts throw descriptive std::runtime_error
    EXPECT_THROW((void)lineRef->color(), std::runtime_error);
    EXPECT_THROW((void)(*lineRef), std::runtime_error);
}

TEST(DynamicPoolTest, TEST_DP_09_RAIICleanDestruction) {
    DrawableLine::aliveCount = 0;
    AnotherSubclass::aliveCount = 0;

    {
        DynamicPool pool;
        auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
        auto p2 = pool.create<Point<double, 2>>(3.0, 4.0);
        pool.create<DrawableLine>(pool.get(p1), pool.get(p2), "orange");
        pool.create<AnotherSubclass>();

        EXPECT_EQ(DrawableLine::aliveCount, 1);
        EXPECT_EQ(AnotherSubclass::aliveCount, 1);
        EXPECT_EQ(pool.activeCount(), 4u);
    }

    // Pool out of scope: all subclasses and objects cleanly destructed
    EXPECT_EQ(DrawableLine::aliveCount, 0);
    EXPECT_EQ(AnotherSubclass::aliveCount, 0);
}

TEST(DynamicPoolTest, TEST_DP_10_UpdateAllAndClear) {
    DynamicPool pool;
    auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
    auto p2 = pool.create<Point<double, 2>>(5.0, 0.0);
    auto line = pool.create<DLine<double, 2>>(pool.get(p1), pool.get(p2));

    EXPECT_DOUBLE_EQ(pool.get(line)->getLength(), 5.0);

    // Move p2
    pool.get(p2)->setPosition({10.0, 0.0});
    // Call pool.updateAll()
    pool.updateAll();
    EXPECT_DOUBLE_EQ(pool.get(line)->getLength(), 10.0);

    // Clear pool
    pool.clear();
    EXPECT_EQ(pool.activeCount(), 0u);
    EXPECT_FALSE(pool.isValid(p1));
    EXPECT_FALSE(pool.isValid(p2));
    EXPECT_FALSE(pool.isValid(line));
}
