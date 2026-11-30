#include <catch2/catch_test_macros.hpp>

#include "solaredge/Core/Events.h"

using sse::events::DebrisType;
using sse::events::DebrisTypeFromName;
using sse::events::DebrisTypeToString;

TEST_CASE("DebrisType round-trips for all supported classes", "[events][taxonomy]") {
    REQUIRE(DebrisTypeToString(DebrisType::Debris) == "debris");
    REQUIRE(DebrisTypeToString(DebrisType::Dirt) == "dirt");
    REQUIRE(DebrisTypeToString(DebrisType::Dust) == "dust");
    REQUIRE(DebrisTypeToString(DebrisType::Leaf) == "leaf");
    REQUIRE(DebrisTypeToString(DebrisType::BirdDropping) == "bird_dropping");
    REQUIRE(DebrisTypeToString(DebrisType::None) == "none");
    REQUIRE(DebrisTypeToString(DebrisType::Unknown) == "unknown");

    REQUIRE(DebrisTypeFromName("debris") == DebrisType::Debris);
    REQUIRE(DebrisTypeFromName("dirt") == DebrisType::Dirt);
    REQUIRE(DebrisTypeFromName("dust") == DebrisType::Dust);
    REQUIRE(DebrisTypeFromName("leaf") == DebrisType::Leaf);
    REQUIRE(DebrisTypeFromName("bird_dropping") == DebrisType::BirdDropping);
    REQUIRE(DebrisTypeFromName("none") == DebrisType::None);
    REQUIRE(DebrisTypeFromName("unrecognized") == DebrisType::Unknown);
}
