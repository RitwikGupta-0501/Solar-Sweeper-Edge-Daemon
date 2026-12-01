#include "solaredge/App/Application.h"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <unistd.h>
#include <utility>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Core/ShutdownFlag.h"
#include "solaredge/Core/States.h"
#include "solaredge/Hardware/PicoCobsHardwareDriver.h"
#include "solaredge/Hardware/SerialHardwareDriver.h"
#include "solaredge/Mocks/MockHardwareDriver.h"
#include "solaredge/Mocks/MockNetworkClient.h"
#include "solaredge/Mocks/MockVisionEngine.h"
#include "solaredge/Network/MqttNetworkClient.h"
#include "solaredge/Util/Logger.h"
#include "solaredge/Vision/OnnxVisionEngine.h"

namespace sse::app {

namespace {

events::DebrisType ParseDebrisType(const std::string& text) {
    if (text == "dust") return events::DebrisType::Dust;
    if (text == "leaf") return events::DebrisType::Leaf;
    if (text == "bird" || text == "bird_dropping") return events::DebrisType::BirdDropping;
    return events::DebrisType::Unknown;
}

std::string TrimLeadingWhitespace(const std::string& s) {
    const auto pos = s.find_first_not_of(" \t\r\n");
    return (pos == std::string::npos) ? "" : s.substr(pos);
}

} // namespace

Application::Application(config::Config config, bool enableConsole)
    : config_(std::move(config)),
      enableConsole_(enableConsole),
      queue_(config_.system().queueCapacityHint),
      hardware_((config_.mock().enabled && config_.mock().hardwareDriver)
                    ? static_cast<std::unique_ptr<iface::IHardwareDriver>>(
                          std::make_unique<mocks::MockHardwareDriver>(queue_, config_.mock()))
                    : (config_.serial().protocolMode == "pico_cobs")
                          ? static_cast<std::unique_ptr<iface::IHardwareDriver>>(
                                std::make_unique<hw::PicoCobsHardwareDriver>(queue_, config_.serial()))
                          : static_cast<std::unique_ptr<iface::IHardwareDriver>>(
                                std::make_unique<hw::SerialHardwareDriver>(queue_, config_.serial()))),
      network_((config_.mock().enabled && config_.mock().networkClient)
                   ? static_cast<std::unique_ptr<iface::INetworkClient>>(
                         std::make_unique<mocks::MockNetworkClient>(queue_, config_.mock()))
                   : static_cast<std::unique_ptr<iface::INetworkClient>>(
                         std::make_unique<network::MqttNetworkClient>(
                             queue_, config_, "", [this]() {
                                 if (hardware_) {
                                     hardware_->emergencyHalt();
                                 }
                             }))),
      vision_((config_.mock().enabled && config_.mock().visionEngine)
                  ? static_cast<std::unique_ptr<iface::IVisionEngine>>(
                        std::make_unique<mocks::MockVisionEngine>(queue_, config_.mock()))
                  : static_cast<std::unique_ptr<iface::IVisionEngine>>(
                        std::make_unique<vision::OnnxVisionEngine>(queue_, config_))) {
    if (::pipe2(shutdownPipe_, O_CLOEXEC | O_NONBLOCK) != 0) {
        util::Logger::Warn("Application", "Failed to create shutdown pipe: " + std::string(std::strerror(errno)));
    }
}

Application::~Application() {
    if (hardware_) hardware_->shutdown();
    if (network_) network_->shutdown();
    if (vision_) vision_->shutdown();
    StopConsoleThread();
}

void Application::RequestShutdown() {
    core::g_shutdownRequested.store(true, std::memory_order_relaxed);
}

void Application::StopConsoleThread() {
    if (shutdownPipe_[1] >= 0) {
        const char wakeByte = 1;
        const ssize_t n = ::write(shutdownPipe_[1], &wakeByte, 1);
        (void)n;
    }
    if (consoleThread_.joinable()) {
        consoleThread_.join();
    }
    for (int& fd : shutdownPipe_) {
        if (fd >= 0) {
            ::close(fd);
            fd = -1;
        }
    }
}

int Application::run() {
    core::g_shutdownRequested.store(false, std::memory_order_relaxed);
    util::Logger::SetLevel(config_.system().logLevel);
    util::Logger::Info("Application", "Solar Sweeper Edge Daemon starting");

    core::EdgeStateMachine::SetContext(hardware_.get(), network_.get(), vision_.get(), &queue_,
                                       config_.system().totalSectors,
                                       config_.system().bootMaxRetries,
                                       config_.system().bootTimeoutMs,
                                       config_.system().cleanTimeoutMs,
                                       config_.system().inspectionTimeoutMs,
                                       config_.system().operationMode,
                                       config_.system().sweepDedupDistanceMm,
                                       config_.system().sweepDedupCooldownMs,
                                       config_.system().timeScale);
    core::EdgeStateMachine::start();

    if (enableConsole_) {
        PrintConsoleHelp();
        consoleThread_ = std::thread(&Application::ConsoleLoop, this);
    }

    const float timeScale = (config_.system().timeScale > 0.1f) ? config_.system().timeScale : 1.0f;
    const long long tickIntervalMs = std::max(10LL, static_cast<long long>(250.0f / timeScale));
    auto lastTick = std::chrono::steady_clock::now();
    while (!core::g_shutdownRequested.load(std::memory_order_relaxed)) {
        core::EventVariant event;
        if (queue_.waitPop(event, std::chrono::milliseconds(50))) {
            core::DispatchToFsm(event);
        }
        const auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastTick).count() >= tickIntervalMs) {
            lastTick = now;
            core::EdgeStateMachine::dispatch(events::EvTick{});
        }
    }

    util::Logger::Info("Application", "Shutdown requested -- stopping");
    if (hardware_) hardware_->stopActuators();
    if (hardware_) hardware_->shutdown();
    if (network_) network_->shutdown();
    if (vision_) vision_->shutdown();

    StopConsoleThread();

    util::Logger::Info("Application", "Shutdown complete");
    return 0;
}

void Application::ConsoleLoop() {
    std::string buffer;
    char chunk[256];

    while (!core::g_shutdownRequested.load(std::memory_order_relaxed)) {
        struct pollfd fds[2];
        fds[0] = {STDIN_FILENO, POLLIN, 0};
        fds[1] = {shutdownPipe_[0], POLLIN, 0};
        const nfds_t nfds = (shutdownPipe_[0] >= 0) ? 2 : 1;

        const int timeoutMs = (shutdownPipe_[0] >= 0) ? -1 : 100;
        const int rc = ::poll(fds, nfds, timeoutMs);
        if (rc < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (rc == 0) {
            continue;
        }

        if (nfds == 2 && (fds[1].revents & (POLLIN | POLLHUP | POLLERR))) {
            break;
        }

        if (fds[0].revents & POLLIN) {
            const ssize_t bytesRead = ::read(STDIN_FILENO, chunk, sizeof(chunk));
            if (bytesRead <= 0) {
                break;
            }
            buffer.append(chunk, static_cast<std::size_t>(bytesRead));
            std::size_t nlPos = std::string::npos;
            while ((nlPos = buffer.find('\n')) != std::string::npos) {
                std::string line = buffer.substr(0, nlPos);
                buffer.erase(0, nlPos + 1);
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                HandleConsoleLine(line);
                if (core::g_shutdownRequested.load(std::memory_order_relaxed)) {
                    return;
                }
            }
        } else if (fds[0].revents & (POLLHUP | POLLERR | POLLNVAL)) {
            break;
        }
    }
}

void Application::HandleConsoleLine(const std::string& line) {
    std::istringstream iss(line);
    std::string command;
    iss >> command;

    if (command.empty()) {
        return;
    }
    if (command == "start") {
        int startSector = 0;
        if (iss >> startSector) {
            queue_.push(events::EvStart{{}, startSector});
        } else {
            queue_.push(events::EvStart{});
        }
    } else if (command == "debris") {
        std::string typeText;
        iss >> typeText;
        events::EvDebrisDetected ev;
        ev.sectorId = -1;
        ev.debrisType = ParseDebrisType(typeText);
        ev.confidence = 1.0f;
        queue_.push(std::move(ev));
    } else if (command == "clear") {
        queue_.push(events::EvSectorClear{{}, -1});
    } else if (command == "network-lost") {
        if (auto m = dynamic_cast<mocks::MockNetworkClient*>(network_.get())) m->simulateNetworkLoss();
    } else if (command == "network-restored") {
        if (auto m = dynamic_cast<mocks::MockNetworkClient*>(network_.get())) m->simulateNetworkRestore();
    } else if (command == "estop") {
        std::string reason;
        std::getline(iss, reason);
        reason = TrimLeadingWhitespace(reason);
        if (reason.empty()) {
            reason = "console";
        }
        if (auto m = dynamic_cast<mocks::MockHardwareDriver*>(hardware_.get())) {
            m->triggerSyntheticEstop(reason);
        } else {
            core::g_estop_flag.store(true, std::memory_order_release);
            if (hardware_) {
                hardware_->emergencyHalt();
            }
            queue_.push(events::EvEmergencyStop{{}, reason});
        }
    } else if (command == "estop-clear") {
        queue_.push(events::EvEmergencyCleared{});
    } else if (command == "quit" || command == "exit") {
        RequestShutdown();
    } else if (command == "help") {
        PrintConsoleHelp();
    } else {
        util::Logger::Warn("Console", "unknown command '" + command + "' -- try 'help'");
    }
}

void Application::PrintConsoleHelp() {
    std::cout << "\nAvailable commands:\n"
                 "  start              begin a cleaning pass\n"
                 "  debris <type>      report debris in the current sector (dust|leaf|bird|unknown)\n"
                 "  clear              report the current sector as clear\n"
                 "  network-lost       simulate an MQTT/Wi-Fi drop\n"
                 "  network-restored   simulate the network coming back\n"
                 "  estop [reason]     trigger a synthetic emergency stop\n"
                 "  estop-clear        clear the emergency stop and re-run boot self-test\n"
                 "  quit               shut the daemon down\n"
              << std::endl;
}

} // namespace sse::app
