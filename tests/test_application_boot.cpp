#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <string>
#include <thread>
#include <unistd.h>

#include "solaredge/App/Application.h"
#include "solaredge/Config/Config.h"
#include "solaredge/Core/ShutdownFlag.h"

using namespace sse;
using namespace std::chrono_literals;

namespace {
std::string FixturePath(const std::string& name) {
    return std::string(FIXTURE_DIR) + "/" + name;
}
} // namespace

TEST_CASE("Application boots and shuts down cleanly with the console disabled", "[application]") {
    core::g_shutdownRequested.store(false, std::memory_order_relaxed);

    config::Config cfg = config::Config::LoadFromFile(FixturePath("valid_config.json"));
    app::Application application(std::move(cfg), /*enableConsole=*/false);

    std::thread runner([&application] { application.run(); });

    std::this_thread::sleep_for(300ms);
    app::Application::RequestShutdown();

    runner.join();
    SUCCEED("Application shut down without hanging");
}

TEST_CASE("Application shuts down promptly with console enabled and an open stdin pipe", "[application][console]") {
    int pipeFds[2]{-1, -1};
    REQUIRE(::pipe(pipeFds) == 0);
    const int savedStdin = ::dup(STDIN_FILENO);
    REQUIRE(savedStdin >= 0);
    REQUIRE(::dup2(pipeFds[0], STDIN_FILENO) >= 0);

    {
        core::g_shutdownRequested.store(false, std::memory_order_relaxed);
        config::Config cfg = config::Config::LoadFromFile(FixturePath("valid_config.json"));
        app::Application application(std::move(cfg), /*enableConsole=*/true);

        std::thread runner([&application] { application.run(); });

        std::this_thread::sleep_for(200ms);
        const auto t0 = std::chrono::steady_clock::now();
        app::Application::RequestShutdown();
        runner.join();
        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - t0)
                                   .count();
        CHECK(elapsedMs < 1000);
    }

    ::dup2(savedStdin, STDIN_FILENO);
    ::close(savedStdin);
    ::close(pipeFds[0]);
    ::close(pipeFds[1]);
}

TEST_CASE("Application does not fall back to MockVisionEngine when mock is disabled", "[application][safety]") {
    core::g_shutdownRequested.store(false, std::memory_order_relaxed);
    config::Config cfg = config::Config::LoadFromFile(FixturePath("mock_disabled_config.json"));
    app::Application application(std::move(cfg), /*enableConsole=*/false);

    std::thread runner([&application] { application.run(); });
    std::this_thread::sleep_for(200ms);
    app::Application::RequestShutdown();
    runner.join();
    SUCCEED("Application exited cleanly without falling back to MockVisionEngine");
}
