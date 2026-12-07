#include "luma/algo/homography_mapper.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace {

using luma::algo::CalibrationPair;
using luma::algo::HomographyFitStats;
using luma::algo::HomographyMapper;

bool nearEq(float a, float b, float eps = 1e-2f) {
    return std::fabs(a - b) <= eps;
}

}  // namespace

LUMA_TEST(H01_ExactPerspective4PointAndInverseRoundTrip) {
    // True projective transform from desk (X, Y) to global camera (u, v):
    // Simulates an oblique overhead camera looking down at the desk.
    auto trueProject = [](float x_mm, float y_mm) -> std::pair<float, float> {
        const double denom = 1.0 + 0.0012 * static_cast<double>(x_mm) - 0.0004 * static_cast<double>(y_mm);
        const double u = (0.55 - 0.0018 * static_cast<double>(y_mm) + 0.0002 * static_cast<double>(x_mm)) / denom;
        const double v = (0.12 + 0.0024 * static_cast<double>(x_mm) + 0.0001 * static_cast<double>(y_mm)) / denom;
        return {static_cast<float>(u), static_cast<float>(v)};
    };

    const std::vector<std::pair<float, float>> desk_corners = {
        {160.0f, 120.0f},
        {340.0f, 120.0f},
        {340.0f, -80.0f},
        {160.0f, -80.0f},
    };

    std::vector<CalibrationPair> pairs;
    for (const auto& c : desk_corners) {
        const auto uv = trueProject(c.first, c.second);
        pairs.push_back(CalibrationPair{uv.first, uv.second, c.first, c.second});
    }

    HomographyMapper mapper;
    HomographyFitStats stats{};
    const auto st = mapper.fit(pairs, &stats);
    LUMA_EXPECT_TRUE(st.ok());
    LUMA_EXPECT_TRUE(mapper.isValid());
    LUMA_EXPECT_EQ(stats.num_points, std::size_t{4});
    LUMA_EXPECT_TRUE(stats.rms_error_mm < 0.05f);
    LUMA_EXPECT_TRUE(stats.max_error_mm < 0.05f);

    // Interior test point (not part of calibration set) must match exact projective geometry.
    const float test_x = 255.0f;
    const float test_y = 35.0f;
    const auto uv = trueProject(test_x, test_y);
    const auto mapped = mapper.mapNormalizedToDesk(uv.first, uv.second);
    LUMA_EXPECT_TRUE(mapped.has_value());
    LUMA_EXPECT_TRUE(nearEq(mapped->x, test_x, 0.1f));
    LUMA_EXPECT_TRUE(nearEq(mapped->y, test_y, 0.1f));

    // Inverse mapping desk -> normalized pixel must round-trip cleanly.
    const auto back_uv = mapper.mapDeskToNormalized(test_x, test_y);
    LUMA_EXPECT_TRUE(back_uv.has_value());
    LUMA_EXPECT_TRUE(nearEq(back_uv->x, uv.first, 1e-4f));
    LUMA_EXPECT_TRUE(nearEq(back_uv->y, uv.second, 1e-4f));
}

LUMA_TEST(H02_OverdeterminedLeastSquaresReportsResidual) {
    // 6-point overdetermined fit with small realistic pixel noise.
    std::vector<CalibrationPair> pairs = {
        {0.20f, 0.20f, 180.0f, 100.0f},
        {0.80f, 0.20f, 180.0f, -80.0f},
        {0.80f, 0.80f, 360.0f, -80.0f},
        {0.20f, 0.80f, 360.0f, 100.0f},
        {0.50f, 0.50f, 271.5f, 11.0f},   // ~1.8mm noise
        {0.50f, 0.20f, 179.0f, 9.5f},    // ~1.1mm noise
    };

    HomographyMapper mapper;
    HomographyFitStats stats{};
    LUMA_EXPECT_TRUE(mapper.fit(pairs, &stats).ok());
    LUMA_EXPECT_EQ(stats.num_points, std::size_t{6});
    LUMA_EXPECT_TRUE(stats.rms_error_mm < 2.0f);
    LUMA_EXPECT_TRUE(stats.max_error_mm < 3.0f);

    const auto mid = mapper.mapNormalizedToDesk(0.50f, 0.50f);
    LUMA_EXPECT_TRUE(mid.has_value());
    LUMA_EXPECT_TRUE(nearEq(mid->x, 270.0f, 2.5f));
    LUMA_EXPECT_TRUE(nearEq(mid->y, 10.0f, 2.5f));
}

LUMA_TEST(H03_RejectsDegenerateCollinearTwistedAndNonFinite) {
    HomographyMapper mapper;
    LUMA_EXPECT_FALSE(mapper.isValid());
    LUMA_EXPECT_FALSE(mapper.mapNormalizedToDesk(0.5f, 0.5f).has_value());

    // Too few points (< 4)
    LUMA_EXPECT_FALSE(mapper.fit({
                                     {0.1f, 0.1f, 100.0f, 0.0f},
                                     {0.9f, 0.1f, 200.0f, 0.0f},
                                     {0.5f, 0.9f, 150.0f, 100.0f},
                                 })
                          .ok());

    // Collinear image points
    LUMA_EXPECT_FALSE(mapper.fit({
                                     {0.1f, 0.1f, 150.0f, 50.0f},
                                     {0.3f, 0.3f, 200.0f, 0.0f},
                                     {0.6f, 0.6f, 250.0f, -50.0f},
                                     {0.9f, 0.9f, 300.0f, -100.0f},
                                 })
                          .ok());

    // NaN input
    LUMA_EXPECT_FALSE(mapper.fit({
                                     {std::numeric_limits<float>::quiet_NaN(), 0.2f, 180.0f, 80.0f},
                                     {0.8f, 0.2f, 180.0f, -80.0f},
                                     {0.8f, 0.8f, 340.0f, -80.0f},
                                     {0.2f, 0.8f, 340.0f, 80.0f},
                                 })
                          .ok());

    // Bowtie / twisted quad (two corners swapped) straddles projective horizon
    LUMA_EXPECT_FALSE(mapper.fit({
                                     {0.2f, 0.2f, 180.0f, 80.0f},
                                     {0.8f, 0.2f, 180.0f, -80.0f},
                                     {0.2f, 0.8f, 340.0f, -80.0f},  // swapped
                                     {0.8f, 0.8f, 340.0f, 80.0f},   // swapped
                                 })
                          .ok());
}

LUMA_TEST(H04_ConfigSerializeParseAndFilePersistence) {
    HomographyMapper src;
    LUMA_EXPECT_TRUE(src.fit({
                                 {0.20f, 0.25f, 180.0f, 90.0f},
                                 {0.78f, 0.25f, 180.0f, -70.0f},
                                 {0.82f, 0.78f, 340.0f, -70.0f},
                                 {0.18f, 0.78f, 340.0f, 90.0f},
                             })
                         .ok());

    const std::string text = src.serializeConfig();
    HomographyMapper dst;
    HomographyFitStats stats{};
    LUMA_EXPECT_TRUE(dst.loadFromConfigText(text, &stats).ok());
    LUMA_EXPECT_TRUE(dst.isValid());
    LUMA_EXPECT_TRUE(stats.rms_error_mm < 0.1f);

    const auto p1 = src.mapNormalizedToDesk(0.45f, 0.55f);
    const auto p2 = dst.mapNormalizedToDesk(0.45f, 0.55f);
    LUMA_EXPECT_TRUE(p1.has_value() && p2.has_value());
    LUMA_EXPECT_TRUE(nearEq(p1->x, p2->x, 0.05f));
    LUMA_EXPECT_TRUE(nearEq(p1->y, p2->y, 0.05f));

    // File round-trip
    const std::string tmp_path = "/tmp/luma_test_homography.cfg";
    LUMA_EXPECT_TRUE(src.saveToFile(tmp_path).ok());
    HomographyMapper from_file;
    LUMA_EXPECT_TRUE(from_file.loadFromFile(tmp_path).ok());
    const auto p3 = from_file.mapNormalizedToDesk(0.45f, 0.55f);
    LUMA_EXPECT_TRUE(p3.has_value());
    LUMA_EXPECT_TRUE(nearEq(p1->x, p3->x, 0.05f));
    std::remove(tmp_path.c_str());

    // Malformed text rejected
    HomographyMapper bad;
    LUMA_EXPECT_FALSE(bad.loadFromConfigText("unknown_key 1 2 3 4\n").ok());
}

LUMA_TEST(H05_AutoFallbackToAffinePreventsFalseHorizonExplosion) {
    // Real-world RK3588 small noisy 4-point desktop quad where unregularized 8-DOF projective
    // pulls a false horizon (w = 0) inside the camera FOV near u = 0.39.
    const std::vector<CalibrationPair> noisy_small_quad = {
        {0.326f, 0.601f, 251.0f, 43.0f},
        {0.266f, 0.612f, 180.0f, 45.0f},
        {0.265f, 0.640f, 251.0f, -32.0f},
        {0.216f, 0.659f, 179.0f, -35.0f},
    };

    HomographyMapper mapper;
    HomographyFitStats stats{};
    LUMA_EXPECT_TRUE(mapper.fit(noisy_small_quad, &stats).ok());
    LUMA_EXPECT_TRUE(stats.used_affine_fallback);
    LUMA_EXPECT_TRUE(stats.rms_error_mm < 15.0f);

    // Bottle placed slightly right of P1 at (0.405, 0.599) must project cleanly forward (+X),
    // NOT explode to negative X (-415mm)!
    const auto bottle = mapper.mapNormalizedToDesk(0.405f, 0.599f);
    LUMA_EXPECT_TRUE(bottle.has_value());
    LUMA_EXPECT_TRUE(bottle->x > 300.0f && bottle->x < 420.0f);
    LUMA_EXPECT_TRUE(bottle->y > -40.0f && bottle->y < 60.0f);
}

LUMA_TEST_MAIN()
