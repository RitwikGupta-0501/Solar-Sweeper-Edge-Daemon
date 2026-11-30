#pragma once

#include <cstdint>

#include "solaredge/Vision/VisionTypes.h"

namespace sse::vision {

class ICameraSource {
public:
    virtual ~ICameraSource() = default;

    virtual bool openDevice() = 0;
    virtual bool startStreaming() = 0;
    virtual bool grabFrame(CameraFrame& outFrame, int timeoutMs = 1000) = 0;
    virtual void stopStreaming() = 0;
    virtual void closeDevice() = 0;

    virtual bool isStreaming() const = 0;
    virtual int width() const = 0;
    virtual int height() const = 0;
    virtual int fps() const = 0;
    virtual uint32_t activePixelFormat() const = 0;
};

} // namespace sse::vision
