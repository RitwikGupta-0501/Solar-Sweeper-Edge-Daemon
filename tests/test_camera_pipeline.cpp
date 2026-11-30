#include <catch2/catch_test_macros.hpp>

#include "solaredge/Vision/V4L2CameraPipeline.h"

TEST_CASE("V4L2CameraPipeline fails cleanly on nonexistent device", "[vision][camera]") {
    sse::vision::V4L2CameraPipeline cam("/dev/nonexistent_video_99", 640, 480, 30);
    REQUIRE_FALSE(cam.isOpened());
    REQUIRE_FALSE(cam.isStreaming());
    REQUIRE_FALSE(cam.openDevice());
    REQUIRE_FALSE(cam.startStreaming());

    sse::vision::CameraFrame frame;
    REQUIRE_FALSE(cam.grabFrame(frame, 10));
    cam.stopStreaming();
    cam.closeDevice();
}
