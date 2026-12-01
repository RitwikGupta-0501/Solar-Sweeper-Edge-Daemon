#include "solaredge/Vision/SpatialCoordinateMapper.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace sse::vision {

SpatialCoordinateMapper::SpatialCoordinateMapper(int cameraWidth, int cameraHeight,
                                                 float panelHeightM, float lookAheadM,
                                                 int totalNozzles, float gantrySpeedMps,
                                                 std::unordered_map<int, config::VisionClassDef> classMap,
                                                 std::string mappingMode,
                                                 float fovXMm, float fovYMm,
                                                 float bridgeHalfWidthMm)
    : cameraWidth_(cameraWidth > 0 ? cameraWidth : 1920),
      cameraHeight_(cameraHeight > 0 ? cameraHeight : 1080),
      panelHeightM_(panelHeightM > 0.0f ? panelHeightM : 1.60f),
      lookAheadM_(lookAheadM > 0.0f ? lookAheadM : 0.20f),
      totalNozzles_(totalNozzles > 0 ? totalNozzles : 4),
      gantrySpeedMps_(gantrySpeedMps > 0.0f ? gantrySpeedMps : 0.15f),
      classMap_(std::move(classMap)),
      mappingMode_(std::move(mappingMode)),
      fovXMm_(fovXMm > 0.0f ? fovXMm : 1428.7f),
      fovYMm_(fovYMm > 0.0f ? fovYMm : 822.5f),
      bridgeHalfWidthMm_(bridgeHalfWidthMm >= 0.0f ? bridgeHalfWidthMm : 70.0f) {
    if (classMap_.empty()) {
        classMap_[0] = {"dust", "dry_clean"};
        classMap_[1] = {"leaf", "dry_clean"};
        classMap_[2] = {"bird_dropping", "wet_clean"};
    }
}

void SpatialCoordinateMapper::setBridgePositionMm(float bridgeXmm) {
    hasBridgePos_ = true;
    bridgeXmm_ = bridgeXmm;
}

void SpatialCoordinateMapper::clearBridgePosition() {
    hasBridgePos_ = false;
}

BoundingBox SpatialCoordinateMapper::invertLetterbox(const BoundingBox& netBox,
                                                     const PreprocessingParams& prep) const {
    float x1 = netBox.x1;
    float y1 = netBox.y1;
    float x2 = netBox.x2;
    float y2 = netBox.y2;

    if (prep.isStretch) {
        if (prep.scaleX <= 0.0f || prep.scaleY <= 0.0f) {
            return netBox;
        }
        x1 = netBox.x1 / prep.scaleX;
        y1 = netBox.y1 / prep.scaleY;
        x2 = netBox.x2 / prep.scaleX;
        y2 = netBox.y2 / prep.scaleY;
    } else {
        if (prep.scale <= 0.0f) {
            return netBox;
        }
        x1 = (netBox.x1 - prep.padX) / prep.scale;
        y1 = (netBox.y1 - prep.padY) / prep.scale;
        x2 = (netBox.x2 - prep.padX) / prep.scale;
        y2 = (netBox.y2 - prep.padY) / prep.scale;
    }

    // Boundary clamping to camera sensor dimensions
    x1 = std::max(0.0f, std::min(x1, static_cast<float>(cameraWidth_ - 1)));
    y1 = std::max(0.0f, std::min(y1, static_cast<float>(cameraHeight_ - 1)));
    x2 = std::max(0.0f, std::min(x2, static_cast<float>(cameraWidth_ - 1)));
    y2 = std::max(0.0f, std::min(y2, static_cast<float>(cameraHeight_ - 1)));

    return BoundingBox{x1, y1, x2, y2};
}

Detection SpatialCoordinateMapper::mapToPhysical(const BoundingBox& netBox,
                                                 int classId,
                                                 float confidence,
                                                 const PreprocessingParams& prep) const {
    Detection det;
    det.classId = classId;
    det.confidence = confidence;

    auto it = classMap_.find(classId);
    if (it != classMap_.end()) {
        det.debrisType = events::DebrisTypeFromName(it->second.name);
        det.action = it->second.action;
    } else {
        det.debrisType = events::DebrisType::Unknown;
        det.action = "dry_clean";
    }

    det.box = invertLetterbox(netBox, prep);

    const float centerX = (det.box.x1 + det.box.x2) * 0.5f;
    const float centerY = (det.box.y1 + det.box.y2) * 0.5f;

    if (mappingMode_ == "overhead_ec01") {
        // Overhead EC01 camera: image X -> world X_mm, image Y -> world Y_mm
        const float xMinWorld = 750.0f - fovXMm_ * 0.5f;
        const float yMinWorld = -fovYMm_ * 0.5f;
        det.physicalXmm = xMinWorld + (centerX / static_cast<float>(cameraWidth_)) * fovXMm_;
        det.physicalYmm = yMinWorld + (centerY / static_cast<float>(cameraHeight_)) * fovYMm_;

        // EC01 panel ROI: X in [150, 1350], Y in [-315, +315]
        constexpr float kPanelMinX = 150.0f;
        constexpr float kPanelMaxX = 1350.0f;
        constexpr float kPanelMinY = -315.0f;
        constexpr float kPanelMaxY = 315.0f;

        if (det.physicalXmm < kPanelMinX || det.physicalXmm > kPanelMaxX ||
            det.physicalYmm < kPanelMinY || det.physicalYmm > kPanelMaxY) {
            det.outOfRoi = true;
            det.action = "none";
        }

        if (hasBridgePos_ && std::abs(det.physicalXmm - bridgeXmm_) < bridgeHalfWidthMm_) {
            det.occluded = true;
            det.action = "none";
        }

        // Assign EC01 Zones A/B/C (0/1/2) across Y in [-315, +315]
        const float zoneSpan = (kPanelMaxY - kPanelMinY) / static_cast<float>(std::max(1, totalNozzles_));
        int zoneId = static_cast<int>((det.physicalYmm - kPanelMinY) / zoneSpan);
        zoneId = std::max(0, std::min(zoneId, totalNozzles_ - 1));
        det.targetNozzleId = zoneId;
        return det;
    }

    // Transverse Y coordinate across panel height (in mm)
    const float panelHeightMm = panelHeightM_ * 1000.0f;
    det.physicalYmm = (centerX / static_cast<float>(cameraWidth_)) * panelHeightMm;

    // Longitudinal X coordinate along look-ahead axis (in mm):
    // 0 = optical horizon (top of frame, centerY=0 -> full lookAhead delay);
    // lookAheadM_ * 1000 = under nozzle manifold (bottom of frame, centerY=cameraHeight -> 0ms delay).
    const float lookAheadMm = lookAheadM_ * 1000.0f;
    const float ratioX = centerY / static_cast<float>(cameraHeight_);
    det.physicalXmm = std::max(0.0f, std::min(ratioX * lookAheadMm, lookAheadMm));

    det.targetNozzleId = selectNozzle(det.physicalYmm);

    return det;
}

int SpatialCoordinateMapper::selectNozzle(float physicalYmm) const {
    if (totalNozzles_ <= 1) {
        return 0;
    }

    const float panelHeightMm = panelHeightM_ * 1000.0f;
    const float zoneHeight = panelHeightMm / static_cast<float>(totalNozzles_);
    if (zoneHeight <= 0.0f) {
        return 0;
    }

    int nozzleId = static_cast<int>(physicalYmm / zoneHeight);
    if (nozzleId < 0) {
        nozzleId = 0;
    } else if (nozzleId >= totalNozzles_) {
        nozzleId = totalNozzles_ - 1;
    }
    return nozzleId;
}

int SpatialCoordinateMapper::calculateActuationDelayMs(float physicalXmm, float elapsedProcessingMs) const {
    if (gantrySpeedMps_ <= 0.0f) {
        return 0;
    }

    const float lookAheadMm = lookAheadM_ * 1000.0f;
    const float clampedX = std::max(0.0f, physicalXmm);
    const float remainingMm = lookAheadMm - clampedX;
    if (remainingMm <= 0.0f) {
        return 0;
    }

    const float speedMmPerSec = gantrySpeedMps_ * 1000.0f;
    const float delayMs = (remainingMm / speedMmPerSec) * 1000.0f - std::max(0.0f, elapsedProcessingMs);
    if (delayMs <= 0.0f) {
        return 0;
    }
    return static_cast<int>(std::round(delayMs));
}

} // namespace sse::vision
