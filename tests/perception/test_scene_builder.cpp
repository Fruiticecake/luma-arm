#include "luma/perception/vision_types.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

namespace {

constexpr float kEps = 1e-4f;

bool nearEq(float a, float b) {
    return std::fabs(a - b) <= kEps;
}

}  // namespace

LUMA_TEST(SceneBuilderFlagsAndEmptyInput) {
    const std::vector<luma::perception::Detection> empty_dets;
    const auto empty_scene = luma::perception::SceneBuilder::buildSceneState(empty_dets, 1234, 1);
    LUMA_EXPECT_EQ(empty_scene.timestamp_ms, static_cast<luma::core::SteadyMs>(1234));
    LUMA_EXPECT_EQ(empty_scene.camera_id, static_cast<uint8_t>(1));
    LUMA_EXPECT_EQ(empty_scene.has_person, static_cast<uint8_t>(0));
    LUMA_EXPECT_EQ(empty_scene.has_book, static_cast<uint8_t>(0));
    LUMA_EXPECT_EQ(empty_scene.has_phone, static_cast<uint8_t>(0));

    const std::vector<luma::perception::Detection> dets = {
        {0, "person", 0.91f, 10.0f, 10.0f, 200.0f, 400.0f},
        {73, "book", 0.78f, 300.0f, 200.0f, 500.0f, 400.0f},
        {67, "cell phone", 0.66f, 520.0f, 300.0f, 580.0f, 380.0f},
    };
    const auto scene = luma::perception::SceneBuilder::buildSceneState(dets, 5678, 0);
    LUMA_EXPECT_EQ(scene.has_person, static_cast<uint8_t>(1));
    LUMA_EXPECT_EQ(scene.has_book, static_cast<uint8_t>(1));
    LUMA_EXPECT_EQ(scene.has_phone, static_cast<uint8_t>(1));
}

LUMA_TEST(SceneBuilderSelectsHighestConfidenceAndNormalizes) {
    // 图像 1000 x 800：高置信度书本框 [650..850, 100..300]
    // 中心 cx=750 -> (750/1000 - 0.5)*2 = +0.50
    //      cy=200 -> (200/800  - 0.5)*2 = -0.50
    // 面积 (200 * 200) / (1000 * 800) = 40000 / 800000 = 0.05
    const std::vector<luma::perception::Detection> dets = {
        {73, "book", 0.40f, 0.0f, 0.0f, 100.0f, 100.0f},
        {0, "person", 0.99f, 0.0f, 0.0f, 500.0f, 500.0f},
        {73, "book", 0.88f, 650.0f, 100.0f, 850.0f, 300.0f},
    };

    const auto offset = luma::perception::SceneBuilder::buildTargetOffset(
        dets, 1000, 800, 9999, 42, 0, "book");
    LUMA_EXPECT_EQ(offset.valid, static_cast<uint8_t>(1));
    LUMA_EXPECT_EQ(offset.seq, static_cast<uint32_t>(42));
    LUMA_EXPECT_TRUE(nearEq(offset.dx_norm, 0.50f));
    LUMA_EXPECT_TRUE(nearEq(offset.dy_norm, -0.50f));
    LUMA_EXPECT_TRUE(nearEq(offset.area_ratio, 0.05f));
    LUMA_EXPECT_TRUE(nearEq(offset.confidence, 0.88f));

    // "any" 模式应选出置信度 0.99 的 person
    const auto any_offset = luma::perception::SceneBuilder::buildTargetOffset(
        dets, 1000, 800, 9999, 43, 0, "any");
    LUMA_EXPECT_EQ(any_offset.valid, static_cast<uint8_t>(1));
    LUMA_EXPECT_TRUE(nearEq(any_offset.confidence, 0.99f));

    // 无效图像尺寸返回 valid=0
    const auto bad_dim = luma::perception::SceneBuilder::buildTargetOffset(
        dets, 0, 800, 9999, 44, 0, "book");
    LUMA_EXPECT_EQ(bad_dim.valid, static_cast<uint8_t>(0));
}

LUMA_TEST(EvaluateLightChangeDetectsLampIllumination) {
    std::vector<uint8_t> before(100, 60);
    std::vector<uint8_t> after_same(100, 61);
    const auto m_off = luma::perception::evaluateLightChange(before.data(), after_same.data(),
                                                             before.size());
    LUMA_EXPECT_FALSE(m_off.confirmed_on);
    LUMA_EXPECT_TRUE(nearEq(m_off.delta_mean, 1.0f));

    // Bright hotspot (top 10% pixels jump from 60 -> 220, representing warm lamp glare on desk)
    std::vector<uint8_t> after_lit(100, 62);
    for (std::size_t i = 90; i < 100; ++i) {
        after_lit[i] = 220;
    }
    const auto m_on = luma::perception::evaluateLightChange(before.data(), after_lit.data(),
                                                            before.size());
    LUMA_EXPECT_TRUE(m_on.confirmed_on);
    LUMA_EXPECT_TRUE(m_on.delta_p95 >= 150.0f);
    LUMA_EXPECT_TRUE(m_on.delta_mean >= 15.0f);
}

LUMA_TEST(SceneBuilderDeskObjectsAndMultiLabelOffset) {
    const std::vector<luma::perception::Detection> dets = {
        {73, "book", 0.95f, 100.0f, 100.0f, 300.0f, 300.0f},
        {39, "bottle", 0.72f, 400.0f, 200.0f, 600.0f, 600.0f},
        {41, "cup", 0.86f, 100.0f, 400.0f, 300.0f, 600.0f},
    };

    const auto desk = luma::perception::SceneBuilder::buildDeskObjects(
        dets, 1000, 1000, 4200, 7, 0, 0.92f);
    LUMA_EXPECT_EQ(desk.count, static_cast<uint8_t>(3));
    LUMA_EXPECT_EQ(desk.seq, static_cast<uint32_t>(7));
    // Sorted descending by confidence: book (0.95) -> cup (0.86) -> bottle (0.72)
    LUMA_EXPECT_EQ(std::strcmp(desk.items[0].label, "book"), 0);
    LUMA_EXPECT_EQ(std::strcmp(desk.items[1].label, "cup"), 0);
    LUMA_EXPECT_EQ(std::strcmp(desk.items[2].label, "bottle"), 0);
    // bottle x=[400..600] -> u=0.50; y=[200..600] with anchor 0.92 -> (200 + 0.92*400)/1000 = 0.568
    LUMA_EXPECT_TRUE(nearEq(desk.items[2].u_norm, 0.50f));
    LUMA_EXPECT_TRUE(nearEq(desk.items[2].v_norm, 0.568f));

    // Multi-label offset matches {"bottle", "cup"}, ignores higher-confidence "book"
    const std::vector<std::string> allowed = {"bottle", "cup"};
    const auto off = luma::perception::SceneBuilder::buildMultiLabelTargetOffset(
        dets, 1000, 1000, 4300, 8, 1, allowed);
    LUMA_EXPECT_EQ(off.valid, static_cast<uint8_t>(1));
    LUMA_EXPECT_TRUE(nearEq(off.confidence, 0.86f));
    // cup center (200, 500) -> dx = (0.2 - 0.5)*2 = -0.6, dy = (0.5 - 0.5)*2 = 0.0
    LUMA_EXPECT_TRUE(nearEq(off.dx_norm, -0.60f));
    LUMA_EXPECT_TRUE(nearEq(off.dy_norm, 0.0f));
}

LUMA_TEST_MAIN()
