#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "solaredge/Vision/SpatialCoordinateMapper.h"

using namespace sse::vision;
using Catch::Matchers::WithinAbs;

TEST_CASE("SpatialCoordinateMapper overhead_ec01 maps X/Y, assigns Zones A/B/C, rejects ROI, and masks bridge",
          "[overhead_spatial_mapper]") {
    std::unordered_map<int, sse::config::VisionClassDef> classMap;
    classMap[0] = {"debris", "dry_clean"};
    classMap[1] = {"dirt", "wet_clean"};

    // EC01: 640x368, fov_x=1428.7, fov_y=822.5, 3 zones (A/B/C), bridge half-width=70 mm
    SpatialCoordinateMapper mapper(640, 368, 0.63f, 0.20f, 3, 0.025f, classMap,
                                   "overhead_ec01", 1428.7f, 822.5f, 70.0f);

    PreprocessingParams prep;
    prep.netWidth = 640;
    prep.netHeight = 640;
    prep.scaleX = 1.0f;
    prep.scaleY = 640.0f / 368.0f;
    prep.isStretch = true;

    SECTION("Center of frame maps to world (750 mm, 0 mm) in Zone B (nozzle 1)") {
        const BoundingBox box{310.0f, 310.0f, 330.0f, 330.0f}; // center (320, 320) -> (320, 184) in 640x368
        const Detection det = mapper.mapToPhysical(box, 1, 0.9f, prep);
        REQUIRE_THAT(det.physicalXmm, WithinAbs(750.0f, 5.0f));
        REQUIRE_THAT(det.physicalYmm, WithinAbs(0.0f, 5.0f));
        REQUIRE(det.targetNozzleId == 1);
        REQUIRE_FALSE(det.outOfRoi);
        REQUIRE_FALSE(det.occluded);
        REQUIRE(det.action == "wet_clean");
    }

    SECTION("Top/bottom of panel map to Zone A (0) and Zone C (2)") {
        // Y_world = -210 mm -> imgY = (-210 + 411.25)/822.5 * 368 ~= 90 -> netY ~= 156.5
        const BoundingBox boxA{315.0f, 150.0f, 325.0f, 163.0f};
        const Detection detA = mapper.mapToPhysical(boxA, 0, 0.85f, prep);
        REQUIRE(detA.targetNozzleId == 0);
        REQUIRE_FALSE(detA.outOfRoi);

        // Y_world = +210 mm -> imgY = (210 + 411.25)/822.5 * 368 ~= 278 -> netY ~= 483.5
        const BoundingBox boxC{315.0f, 478.0f, 325.0f, 490.0f};
        const Detection detC = mapper.mapToPhysical(boxC, 0, 0.85f, prep);
        REQUIRE(detC.targetNozzleId == 2);
        REQUIRE_FALSE(detC.outOfRoi);
    }

    SECTION("Detection outside panel ROI (X < 150 or Y > 315) is marked outOfRoi and action='none'") {
        const BoundingBox outsideBox{5.0f, 5.0f, 15.0f, 15.0f};
        const Detection detOut = mapper.mapToPhysical(outsideBox, 0, 0.9f, prep);
        REQUIRE(detOut.outOfRoi);
        REQUIRE(detOut.action == "none");
    }

    SECTION("Detection occluded by gantry bridge is marked occluded and action='none'") {
        mapper.setBridgePositionMm(750.0f);
        const BoundingBox occludedBox{310.0f, 310.0f, 330.0f, 330.0f};
        const Detection detOcc = mapper.mapToPhysical(occludedBox, 1, 0.9f, prep);
        REQUIRE(detOcc.occluded);
        REQUIRE(detOcc.action == "none");
    }
}
