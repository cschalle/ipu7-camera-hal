/*
 * Copyright (C) 2024 Intel Corporation.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/property_ids.h>
#include <libcamera/base/log.h>

#include "ParameterConverter.h"
#include "PlatformData.h"
#include "ParamDataType.h"
#include "CameraContext.h"
#include "AiqResultStorage.h"

namespace libcamera {
using namespace icamera;
LOG_DECLARE_CATEGORY(IPU7)

#define FLICKER_50HZ_PERIOD 10000
#define FLICKER_60HZ_PERIOD 8333
#define LENS_FACING_FRONT 0

template <typename T>
struct ValuePair {
    int ctrlValue;
    T halValue;
};

static const ValuePair<camera_awb_mode_t> awbModeMap[] = {
    {controls::AwbModeAuto, AWB_MODE_AUTO},
    {controls::AwbModeIncandescent, AWB_MODE_INCANDESCENT},
    //{controls::AwbModeTungsten, },
    {controls::AwbModeFluorescent, AWB_MODE_FLUORESCENT},
    //{controls::AwbModeIndoor, },
    {controls::AwbModeDaylight, AWB_MODE_DAYLIGHT},
    {controls::AwbModeCloudy, AWB_MODE_FULL_OVERCAST},
    //{controls::AwbModeCustom, },
};

/* libcamera's AfMode has only Manual/Auto/Continuous (no Macro, and no
 * Video/Picture split for continuous -- AFStateMachine already treats both
 * the same way internally), so those HAL modes have no distinct control value
 * to be reached through and are intentionally left unmapped here. */
static const ValuePair<camera_af_mode_t> afModeMap[] = {
    {controls::AfModeManual, AF_MODE_OFF},
    {controls::AfModeAuto, AF_MODE_AUTO},
    {controls::AfModeContinuous, AF_MODE_CONTINUOUS_PICTURE},
};

static const ValuePair<camera_test_pattern_mode_t> testPatternMap[] = {
    {controls::draft::TestPatternModeOff, TEST_PATTERN_OFF},
    {controls::draft::TestPatternModeSolidColor, SOLID_COLOR},
    {controls::draft::TestPatternModeColorBars, COLOR_BARS},
    {controls::draft::TestPatternModeColorBarsFadeToGray, COLOR_BARS_FADE_TO_GRAY},
    {controls::draft::TestPatternModePn9, PN9},
    {controls::draft::TestPatternModeCustom1, TEST_PATTERN_CUSTOM1},
};

/* libcamera has no control to select a tonemap mode or supply tonemap
 * curves at all, so manual tonemap curve selection is no longer reachable
 * through libcamera controls; see convertTonemapControls(), which now just
 * leaves icamera's own internal default (TONEMAP_MODE_CONTRAST_CURVE with its
 * default curve) untouched instead of looking anything up from a control. */

/* libcamera has no single AeAntiBandingMode enum; flicker avoidance is
 * split into AeFlickerMode (Off/Manual/Auto) and a separate AeFlickerPeriod
 * (manual period in us). See initializeCapabilities()/controls2DataContext()
 * for the mapping between those two controls and camera_antibanding_mode_t. */

static const ValuePair<camera_statistics_face_detect_mode_t> faceDetectModeMap[] = {
    {controls::draft::FaceDetectModeOff, CAMERA_STATISTICS_FACE_DETECT_MODE_OFF},
    {controls::draft::FaceDetectModeSimple, CAMERA_STATISTICS_FACE_DETECT_MODE_SIMPLE},
};

/* Persist controls across requests. DataContext slots are reused in a ring
 * and may contain settings from older requests, so they cannot provide
 * defaults for omitted controls. */
struct ActiveSettings {
    bool aeManual = false;
    int64_t manualExpTimeUs = 0;
    int32_t manualIso = 0;

    int32_t flickerModeCtrl = controls::AeFlickerModeOff;
    /* -1: no manual flicker period has ever been set. AeFlickerPeriod's
     * contract is that Manual mode with no period set leaves cancellation
     * off, not some guessed region. */
    int32_t flickerPeriodUs = -1;

    bool awbEnable = true;
    int32_t awbModeCtrl = controls::AwbModeAuto;
    float colorMatrix[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    float colorGains[2] = {1.0f, 1.0f};

    int32_t afModeCtrl = controls::AfModeAuto;
};

static std::mutex sActiveSettingsLock;
static std::map<int, ActiveSettings> sActiveSettings;

static ActiveSettings& activeSettingsFor(int cameraId) {
    std::lock_guard<std::mutex> lock(sActiveSettingsLock);
    return sActiveSettings[cameraId];
}

template <typename T>
static bool getCtlValue(T halValue, const ValuePair<T>* table, int tableCount, int* ctrlValue) {
    if (!table || !ctrlValue) return false;

    for (int i = 0; i < tableCount; i++) {
        if (halValue == table[i].halValue) {
            *ctrlValue = table[i].ctrlValue;
            return true;
        }
    }
    return false;
}

template <typename T>
static bool getHalValue(int ctrlValue, const ValuePair<T>* table, int tableCount, T* halValue) {
    if (!table || !halValue) return false;

    for (int i = 0; i < tableCount; i++) {
        if (ctrlValue == table[i].ctrlValue) {
            *halValue = table[i].halValue;
            return true;
        }
    }
    return false;
}

template <typename T, size_t N>
static bool isValueSupported(int32_t value, const std::array<T, N>& array) {
    for (auto &item : array) {
        if (value == item.template get<int32_t>()) return true;
    }
    return false;
}

void ParameterConverter::fillLensStaticMetadata(int cameraId, ControlInfoMap::Map& controls) {
    std::string str = "shading.availableModes";
    auto vSM = PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> lensSM;
    for (auto mode : vSM) {
        if(isValueSupported(mode, controls::draft::LensShadingMapModeValues))
            lensSM.push_back(static_cast<int32_t>(mode));
    }
    /* ControlInfo(Span<const ControlValue>) is undefined behavior on an
     * empty span; some sensors do not report supported lens-shading-map
     * modes. */
    if (!lensSM.empty())
        controls[&controls::draft::LensShadingMapMode] = ControlInfo(lensSM);

    /* libcamera has no LensFocalLength or LensFocusDistance controls
     * (only LensPosition, below); available focal lengths and the minimum
     * focus distance are therefore no longer exposed through this adapter. */

    // focusDistanceCalibration
    // shadingMapSize
    // hyperfocalDistance

    controls[&controls::LensPosition] = ControlInfo(0.0f, 1000.0f);
}

void ParameterConverter::initializeCapabilities(int cameraId, const ControlList& properties,
                                                ControlInfoMap::Map& controls) {
    auto metadata = PlatformData::getStaticMetadata(cameraId);

    // AE
    controls[&controls::AeEnable] = ControlInfo(false, true, true);
    /* libcamera has no separate AeMode or AeLocked input control: the
     * HAL's own aeMode==Off/aeForceLock concepts are both already covered by
     * disabling AeEnable (see controls2DataContext()). */

    // controls::AeMeteringMode
    // controls::AeConstraintMode
    // controls::AeExposureMode

    if (metadata->mEvRange.size() == 2 && metadata->mEvStep.size() == 2 && metadata->mEvStep[1]) {
        float step = static_cast<float>(metadata->mEvStep[0]) / metadata->mEvStep[1];
        float minV = step * metadata->mEvRange[0];
        float maxV = step * metadata->mEvRange[1];
        controls[&controls::ExposureValue] = ControlInfo(minV, maxV, 0.0f);
    }

    std::string str = "sensor.info.exposureTimeRange";
    auto et = PlatformData::getInt64StaticMetadata(cameraId, str);
    if (et.size() == 2) {
        controls[&controls::ExposureTime] = ControlInfo(static_cast<int32_t>(et[0]),
                                                        static_cast<int32_t>(et[1]), 33333);  // us
    }

    str = "sensor.info.sensitivityRange";
    auto range = PlatformData::getInt32StaticMetadata(cameraId, str);
    str = "sensor.maxAnalogSensitivity";
    auto ag = PlatformData::getInt32StaticMetadata(cameraId, str);
    if (range.size() == 2 && ag.size() == 1) {
        /* libcamera Android layer translates AnalogueGain to SENSITIVITY_RANGE and SENSITIVITY
        ** ANDROID_SENSOR_INFO_SENSITIVITY_RANGE is set to [range[0], range[1]]
        ** ANDROID_SENSOR_MAX_ANALOG_SENSITIVITY is set to range[1]
        ** According to our design, the range max is ag*dg, we set the AnalogueGain max to range[1]
        ** as a WA
        */
        float gainMin = static_cast<float>(range[0]);
        float sensitivityMax = static_cast<float>(range[1]);
        controls[&controls::AnalogueGain] = ControlInfo(gainMin, sensitivityMax, gainMin);
        // dGain is not used by libcamera currently, default aGainMax * dGainMax = sensitivityMax
        controls[&controls::DigitalGain] = ControlInfo(1.0f, sensitivityMax / ag[0], 1.0f);
    }

    /* libcamera models flicker avoidance as AeFlickerMode (Off/Manual/
     * Auto) plus a separate AeFlickerPeriod (manual period in us), not as a
     * single Off/50Hz/60Hz/Auto enum; see controls2DataContext() and
     * dataContext2Controls() for the mapping to camera_antibanding_mode_t. */
    bool haveOff = false, have50 = false, have60 = false, haveAuto = false;
    for (auto mode : metadata->mSupportedAntibandingMode) {
        switch (mode) {
        case ANTIBANDING_MODE_OFF: haveOff = true; break;
        case ANTIBANDING_MODE_50HZ: have50 = true; break;
        case ANTIBANDING_MODE_60HZ: have60 = true; break;
        case ANTIBANDING_MODE_AUTO: haveAuto = true; break;
        default: break;
        }
    }
    std::vector<ControlValue> flickerModes;
    if (haveOff) flickerModes.push_back(static_cast<int32_t>(controls::AeFlickerModeOff));
    if (have50 || have60) flickerModes.push_back(static_cast<int32_t>(controls::AeFlickerModeManual));
    if (haveAuto) flickerModes.push_back(static_cast<int32_t>(controls::AeFlickerModeAuto));
    if (!flickerModes.empty()) {
        controls[&controls::AeFlickerMode] = ControlInfo(flickerModes);
        controls[&controls::AeFlickerPeriod] =
            ControlInfo(FLICKER_60HZ_PERIOD, FLICKER_50HZ_PERIOD, FLICKER_50HZ_PERIOD);
    }

    // AWB
    controls[&controls::AwbEnable] = ControlInfo(true, false, true);
    controls[&controls::AwbLocked] = ControlInfo(true, false);

    std::vector<ControlValue> awbModes;
    for (auto mode : metadata->mSupportedAwbMode) {
        int32_t ctrlValue = 0;
        if (getCtlValue(mode, awbModeMap, ARRAY_SIZE(awbModeMap), &ctrlValue)) {
            awbModes.push_back(ctrlValue);
        }
    }
    if (!awbModes.empty())
        controls[&controls::AwbMode] = ControlInfo(awbModes);

     controls[&controls::draft::AePrecaptureTrigger] =
        ControlInfo(controls::draft::AePrecaptureTriggerValues);

    /* libcamera has no ColorCorrectionMode/ColorCorrectionGains (RGGB)
     * controls; manual colour correction is expressed as ColourGains (a real
     * Red/Blue pair, applied only while AwbEnable is false) plus the matrix
     * below. See controls2DataContext()/convertColorCorrectionParameter(). */
    controls[&controls::ColourGains] = ControlInfo(0.0f, 100.0f);
    // controls::ColourTemperature
    controls[&controls::ColourCorrectionMatrix] = ControlInfo(-100.0f, 100.0f);

    // AF
    std::vector<ControlValue> afModes;
    for (auto mode : metadata->mSupportedAfMode) {
        int32_t ctrlValue = 0;
        if (getCtlValue(mode, afModeMap, ARRAY_SIZE(afModeMap), &ctrlValue)) {
            afModes.push_back(ctrlValue);
        }
    }
    if (!afModes.empty())
        controls[&controls::AfMode] = ControlInfo(afModes);

    controls[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);

    str = "control.maxRegions";
    auto regions = PlatformData::getInt32StaticMetadata(cameraId, str);
    std::vector<ControlValue> afMetering;
    afMetering.push_back(static_cast<int32_t>(controls::AfMeteringAuto));
    if (regions.size() == 3 && regions[2] > 0) {
        afMetering.push_back(static_cast<int32_t>(controls::AfMeteringWindows));
    }
    controls[&controls::AfMetering] = ControlInfo(afMetering);
    controls[&controls::AfWindows] = ControlInfo(Rectangle{}, Rectangle{}, Rectangle{});
    // controls::AfRange
    // controls::AfSpeed

    // Advanced
    // controls::Brightness
    // controls::Contrast
    // controls::Lux
    // controls::Saturation
    // controls::SensorBlackLevels
    // controls::FocusFoM

    /* libcamera has no EdgeMode enum; edge enhancement is exposed as the
     * continuous Sharpness control instead. See convertEdgeControls() for the
     * mapping onto icamera's 4 discrete edge levels. */
    str = "edge.availableEdgeModes";
    auto vEM = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    if (!vEM.empty())
        controls[&controls::Sharpness] = ControlInfo(0.0f, 3.0f, 2.0f);

    str = "noiseReduction.availableNoiseReductionModes";
    auto vNRM = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> nrModes;
    for (auto mode : vNRM) {
        if(isValueSupported(mode, controls::draft::NoiseReductionModeValues))
            nrModes.push_back(static_cast<int32_t>(mode));
    }
    if (!nrModes.empty()) {
        controls[&controls::draft::NoiseReductionMode] = ControlInfo(nrModes);
    }

    std::vector<ControlValue> aberrationModes;
    aberrationModes.push_back(
        static_cast<int32_t>(controls::draft::ColorCorrectionAberrationModeOff));
    controls[&controls::draft::ColorCorrectionAberrationMode] = ControlInfo(aberrationModes);

    // Sensor
    // us, <min, max, default>
    int64_t frameDurations[3];
    frameDurations[0] = 33333;
    frameDurations[1] = 66666;
    frameDurations[2] = 33333;
    controls[&controls::FrameDurationLimits] = ControlInfo(frameDurations[0], frameDurations[1],
                                                           frameDurations[2]);
    controls[&controls::FrameDuration] =
        ControlInfo(frameDurations[0] * 1000, frameDurations[1] * 1000, frameDurations[2] * 1000);

    // controls::SensorTemperature
    // controls::draft::SensorRollingShutterSkew

    // Lens
    fillLensStaticMetadata(cameraId, controls);

    // Others
    str = "request.pipelineMaxDepth";
    auto vPMD = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    if (vPMD.size() == 1) {
        int32_t depth = vPMD[0];
        controls[&controls::draft::PipelineDepth] = ControlInfo(depth, depth, depth);
    }

    str = "sync.maxLatency";
    auto vL = icamera::PlatformData::getInt32StaticMetadata(cameraId, str);
    if (vL.size() == 1) {
        int32_t maxLatency = vL[0];
        controls[&controls::draft::MaxLatency] = ControlInfo(maxLatency, maxLatency, maxLatency);
    }

    str = "sensor.availableTestPatternModes";
    auto vTSM = icamera::PlatformData::getInt32StaticMetadata(cameraId, str);
    std::vector<ControlValue> testPM;
    for (auto mode : vTSM) {
        int32_t ctrlValue = 0;
        if (getCtlValue(static_cast<camera_test_pattern_mode_t>(mode), testPatternMap,
                        ARRAY_SIZE(testPatternMap), &ctrlValue)) {
            testPM.push_back(ctrlValue);
        }
    }
    if (!testPM.empty()) {
        controls[&controls::draft::TestPatternMode] = ControlInfo(testPM);
    }

    // Fixme, assign max crop to scaler crop
    Rectangle maxScalerCrop = properties.get(properties::PixelArrayArea).value_or(Rectangle{});
    controls[&controls::ScalerCrop] = ControlInfo(maxScalerCrop, maxScalerCrop, maxScalerCrop);

    /* libcamera has neither SceneMode nor a single Mode3A master switch;
     * each of AE/AWB/AF is already independently enabled/moded via its own
     * control (AeEnable, AwbEnable, AfMode==AfModeManual), so there is
     * nothing left for a scene-mode/3A-mode advertisement to add here. */
    str = "statistics.info.availableFaceDetectModes";
    auto vFaceMode = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> faceDetectModes;
    for (auto mode : vFaceMode) {
        int32_t ctrlValue = 0;
        if (getCtlValue(static_cast<camera_statistics_face_detect_mode_t>(mode), faceDetectModeMap,
                        ARRAY_SIZE(faceDetectModeMap), &ctrlValue)) {
            faceDetectModes.push_back(ctrlValue);
        }
    }
    if (!faceDetectModes.empty())
        controls[&controls::draft::FaceDetectMode] = ControlInfo(faceDetectModes);
}

void ParameterConverter::initProperties(int cameraId, ControlList& properties) {
    std::string str = "sensor.info.pixelArraySize";
    auto pixel = PlatformData::getInt32StaticMetadata(cameraId, str);
    if (pixel.size() == 2) {
        /* PixelArrayArea's top-left corner is always (0,0) per its
         * documentation, so this one Rectangle also serves as the maximum
         * scaler crop. */
        Rectangle cropMax(0, 0, pixel[0], pixel[1]);
        properties.set(properties::PixelArrayArea, cropMax);
        properties.set(properties::ScalerCropMaximum, cropMax);
    }

    str = "sensor.info.physicalSize";
    auto phySize = PlatformData::getFloatStaticMetadata(cameraId, str);
    if (phySize.size() == 2 && pixel.size() == 2) {
        Size unitCellSize(phySize[0] * 1e6f / pixel[0], phySize[1] * 1e6f / pixel[1]);  // nm
        properties.set(properties::UnitCellSize, unitCellSize);
    }

    str = "sensor.info.activeArraySize";
    auto active = PlatformData::getInt32StaticMetadata(cameraId, str);
    if (active.size() == 4) {
        Rectangle activeArea(active[0], active[1], active[2], active[3]);
        properties.set(properties::PixelArrayActiveAreas, { activeArea });
    }

    str = "sensor.orientation";
    int32_t rotation = 0;
    auto orientation = icamera::PlatformData::getInt32StaticMetadata(cameraId, str);
    if (orientation.size() == 1) rotation = orientation[0];
    properties.set(properties::Rotation, rotation);

    str = "lens.facing";
    int32_t value = properties::LocationBack;
    auto facing = PlatformData::getByteStaticMetadata(cameraId, str);
    if (active.size() == 1 && active[0] == LENS_FACING_FRONT)
        value = properties::LocationFront;
    properties.set(properties::Location, value);

    std::string sensorName = PlatformData::getSensorName(cameraId);
    if (sensorName.c_str()) {
        properties.set(properties::Model, sensorName);
    }

    str = "sensor.info.colorFilterArrangement";
    auto vCFA = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    if (vCFA.size() == 1) {
        properties.set(properties::draft::ColorFilterArrangement, static_cast<int32_t>(vCFA[0]));
    }
}

void ParameterConverter::convertEdgeControls(const ControlList& controls,
                                             icamera::DataContext* context) {
    if (!context) return;

    /* libcamera has no EdgeMode enum, only the continuous Sharpness
     * control (0.0 = no sharpening). Map it onto icamera's 4 discrete edge
     * levels; the thresholds reproduce the old Off/Fast/HighQuality/ZSL
     * mapping's levels at a default of 2.0, matching EDGE_MODE_LEVEL_2. */
    float requestSharpness = controls.get(controls::Sharpness).value_or(2.0f);
    icamera::camera_edge_mode_t edgeMode;
    if (requestSharpness <= 0.0f) {
        edgeMode = icamera::EDGE_MODE_LEVEL_4;
    } else if (requestSharpness < 1.5f) {
        edgeMode = icamera::EDGE_MODE_LEVEL_3;
    } else if (requestSharpness < 2.5f) {
        edgeMode = icamera::EDGE_MODE_LEVEL_2;
    } else {
        edgeMode = icamera::EDGE_MODE_LEVEL_1;
    }

    context->mIspParams.edgeMode = edgeMode;
}
void ParameterConverter::convertNRControls(const ControlList& controls,
                                           icamera::DataContext* context) {
    if (!context) return;

    uint8_t mode = controls.get(controls::draft::NoiseReductionMode)
                                .value_or(controls::draft::NoiseReductionModeOff);
    /* When is still capture, the nrMode default value should be HQ. In other case,
       the nrMode default value should be FAST. The default value corresponds to
       NR_MODE_LEVEL_2.
       In addition, we use the same level for OFF and ZSL.
    */
    icamera::camera_nr_mode_t nrMode = icamera::NR_MODE_LEVEL_2;
    if ((mode == controls::draft::NoiseReductionModeOff) ||
        (mode == controls::draft::NoiseReductionModeZSL)) {
        nrMode = icamera::NR_MODE_LEVEL_4;
    } else if (mode == controls::draft::NoiseReductionModeFast &&
        context->mAiqParams.frameUsage == icamera::FRAME_USAGE_STILL) {
        nrMode = icamera::NR_MODE_LEVEL_3;
    } else if (mode == controls::draft::NoiseReductionModeHighQuality &&
        context->mAiqParams.frameUsage != icamera::FRAME_USAGE_STILL) {
        nrMode = icamera::NR_MODE_LEVEL_1;
    }

    context->mIspParams.nrMode = nrMode;
}

void ParameterConverter::convertTonemapControls(const ControlList& controls,
                                                icamera::DataContext* context) {
    /* libcamera has no control to select a tonemap mode or supply
     * tonemap curves, so this is intentionally a no-op: icamera's own
     * internal default (TONEMAP_MODE_CONTRAST_CURVE with its default curve)
     * is left untouched instead of being driven from a (nonexistent)
     * control. */
    (void)controls;
    (void)context;
}

void ParameterConverter::controls2DataContext(int cameraId, const ControlList& controls,
                                              DataContext* context) {
    if (!context) return;

    auto metadata = PlatformData::getStaticMetadata(cameraId);

    dumpControls(controls);

    ActiveSettings& active = activeSettingsFor(cameraId);

    /* libcamera has no Mode3A master switch or separate AeMode/AeLocked
     * controls: AeEnable alone now decides manual vs. auto exposure. An
     * omitted AeEnable keeps the active setting instead of resetting to
     * auto. */
    // AE
    bool aeEnable = controls.get(controls::AeEnable).value_or(!active.aeManual);
    bool enteringManual = !aeEnable && !active.aeManual;
    active.aeManual = !aeEnable;
    context->mAiqParams.aeMode = active.aeManual ? AE_MODE_MANUAL : AE_MODE_AUTO;

    const auto& ev = controls.get(controls::ExposureValue);
    if (ev && metadata->mEvStep.size() == 2 && metadata->mEvStep[1]) {
        float step = static_cast<float>(metadata->mEvStep[0]) / metadata->mEvStep[1];
        context->mAiqParams.evShift = *ev;
        context->mAiqParams.evSetting = *ev / step;
    }

    /* AeFlickerMode and AeFlickerPeriod persist independently of each other
     * in ActiveSettings: switching Manual off and back on must not lose a
     * period set earlier, and a period sent on its own must still apply
     * while Manual is already active. */
    active.flickerModeCtrl = controls.get(controls::AeFlickerMode).value_or(active.flickerModeCtrl);
    const auto& flickerPeriod = controls.get(controls::AeFlickerPeriod);
    if (flickerPeriod) active.flickerPeriodUs = *flickerPeriod;

    if (active.flickerModeCtrl == controls::AeFlickerModeOff) {
        context->mAiqParams.antibandingMode = ANTIBANDING_MODE_OFF;
    } else if (active.flickerModeCtrl == controls::AeFlickerModeAuto) {
        context->mAiqParams.antibandingMode = ANTIBANDING_MODE_AUTO;
    } else if (active.flickerPeriodUs >= 0) {
        context->mAiqParams.antibandingMode =
            (active.flickerPeriodUs <= (FLICKER_50HZ_PERIOD + FLICKER_60HZ_PERIOD) / 2)
                ? ANTIBANDING_MODE_60HZ
                : ANTIBANDING_MODE_50HZ;
    } else {
        context->mAiqParams.antibandingMode = ANTIBANDING_MODE_OFF;
    }

    if (active.aeManual) {
        const auto& et = controls.get(controls::ExposureTime);
        const auto& ag = controls.get(controls::AnalogueGain);

        /* An app switching to manual exposure expects to keep the exposure
         * and gain AE last converged on, not whatever ActiveSettings still
         * holds from the previous time manual was entered. Seed from the
         * latest AE result only on the auto->manual transition; once
         * manual, an omitted value means keep what's already applied, not
         * re-seed from AE again on every later frame. */
        const AiqResult* latestAe = nullptr;
        if (enteringManual && (!et || !ag)) {
            latestAe = CameraContext::getInstance(cameraId)->getAiqResultStorage()->getAiqResult();
            /* getAiqResult() returns a zeroed slot with mSequence == -1
             * before the first frame; its exposure/gain are not real AE
             * output and must not be used to fill in a missing value. */
            if (latestAe && latestAe->mSequence < 0) latestAe = nullptr;
        }

        if (et) {
            active.manualExpTimeUs = *et;
        } else if (latestAe) {
            active.manualExpTimeUs =
                latestAe->mAeResults.exposures[0].exposure[0].exposure_time_us;
        }

        if (ag) {
            /* libcamera use AnalogueGain to set the sensitivity, and DigitalGain is not used
            ** so we set AnalogueGain value to ISO
            */
            active.manualIso = *ag;
        } else if (latestAe) {
            active.manualIso = latestAe->mAeResults.exposures[0].exposure[0].iso;
        }

        context->mAiqParams.manualExpTimeUs = active.manualExpTimeUs;
        context->mAiqParams.manualIso = active.manualIso;
    }

    // controls::AeMeteringMode
    // controls::AeConstraintMode
    // controls::AeExposureMode
    // controls::draft::AePrecaptureTrigger);

    // AWB
    // controls::ColourTemperature
    // controls::draft::ColorCorrectionAberrationMode

    /* As with AE above, an omitted AwbEnable/AwbMode/ColourGains/
     * ColourCorrectionMatrix keeps its active value. */
    active.awbEnable = controls.get(controls::AwbEnable).value_or(active.awbEnable);
    active.awbModeCtrl = controls.get(controls::AwbMode).value_or(active.awbModeCtrl);

    if (!active.awbEnable) {
        context->mAiqParams.awbMode = AWB_MODE_MANUAL_COLOR_TRANSFORM;
    } else if (!getHalValue(active.awbModeCtrl, awbModeMap, ARRAY_SIZE(awbModeMap),
                            &context->mAiqParams.awbMode)) {
        context->mAiqParams.awbMode = AWB_MODE_AUTO;
    }

    /* ColourGains/ColourCorrectionMatrix can only be applied while AWB is
     * disabled; icamera's own AWB algorithm computes these otherwise. */
    if (!active.awbEnable) {
        const auto& ccMatrix = controls.get(controls::ColourCorrectionMatrix);
        if (ccMatrix && ccMatrix->size() == 9) {
            for (size_t i = 0; i < 9; i++) active.colorMatrix[i] = ccMatrix->data()[i];
        }
        for (size_t i = 0; i < 9; i++) {
            context->mAiqParams.manualColorMatrix.color_transform[i / 3][i % 3] = active.colorMatrix[i];
        }

        /* Real ColourGains is a [Red, Blue] pair; icamera's internal format
         * is 4 RGGB gains, so the green channels are left at the reference
         * gain of 1.0. */
        const auto& ccGains = controls.get(controls::ColourGains);
        if (ccGains && ccGains->size() == 2) {
            active.colorGains[0] = ccGains->data()[0];
            active.colorGains[1] = ccGains->data()[1];
        }
        context->mAiqParams.manualColorGains.color_gains_rggb[0] = active.colorGains[0];
        context->mAiqParams.manualColorGains.color_gains_rggb[1] = 1.0f;
        context->mAiqParams.manualColorGains.color_gains_rggb[2] = 1.0f;
        context->mAiqParams.manualColorGains.color_gains_rggb[3] = active.colorGains[1];
    }
    // AF
    /* As with AwbMode above, an omitted AfMode keeps its active value. */
    active.afModeCtrl = controls.get(controls::AfMode).value_or(active.afModeCtrl);
    if (!getHalValue(active.afModeCtrl, afModeMap, ARRAY_SIZE(afModeMap), &context->mAiqParams.afMode)) {
        context->mAiqParams.afMode = AF_MODE_AUTO;
    }

    const auto& afWindows = controls.get(controls::AfWindows);
    if (afWindows) {
        context->mAiqParams.afRegions.clear();
        for (auto const& win : *afWindows) {
            if (win.isNull()) continue;
            camera_window_t w;
            w.left = win.x;
            w.top = win.y;
            w.right = win.x + win.width;
            w.bottom = win.y + win.height;
            w.weight = 1;
            context->mAiqParams.afRegions.push_back(w);
        }
    }

    /* AfTrigger is a one-shot command, not a mode to persist: an app that
     * sends Start once and then omits AfTrigger while it waits for the scan
     * to finish must not have that Start re-applied on every later request.
     * Resolved fresh from this request alone, every time. */
    const auto& afTrigger = controls.get(controls::AfTrigger);
    context->mAiqParams.afTrigger = AF_TRIGGER_IDLE;
    if (afTrigger) {
        context->mAiqParams.afTrigger =
            (*afTrigger == controls::AfTriggerStart) ? AF_TRIGGER_START : AF_TRIGGER_CANCEL;
    }

    // controls::AfRange
    // controls::AfSpeed
    // controls::AfMetering
    // controls::AfPause

    // controls::FocusFoM

    // Advanced
    // controls::Brightness
    // controls::Contrast
    // controls::Lux
    // controls::Saturation

    convertNRControls(controls, context);

    // Sensor
    // controls::SensorBlackLevels
    // controls::FrameDuration
    const auto& frameDurationLimits = controls.get(controls::FrameDurationLimits);
    if (frameDurationLimits) {
        context->mAiqParams.aeFpsRange.min = 1'000'000 / frameDurationLimits->data()[1];
        context->mAiqParams.aeFpsRange.max = 1'000'000 / frameDurationLimits->data()[0];
    }

    const auto& testM = controls.get(controls::draft::TestPatternMode);
    if (testM) {
        camera_test_pattern_mode_t testMode = TEST_PATTERN_OFF;
        if (getHalValue(*testM, testPatternMap, ARRAY_SIZE(testPatternMap), &testMode)) {
            context->mAiqParams.testPatternMode = testMode;
        }
    }

    // Lens
    if (context->mAiqParams.afMode == AF_MODE_OFF) {
        const auto& lensPos = controls.get(controls::LensPosition);
        if (lensPos) {
            context->mAiqParams.focusDistance = *lensPos;
        }
    }

    const auto& sM = controls.get(controls::draft::LensShadingMapMode);
    if (sM) {
        context->mAiqParams.lensShadingMapMode =
            (*sM == controls::draft::LensShadingMapModeOn) ? LENS_SHADING_MAP_MODE_ON
                                                           : LENS_SHADING_MAP_MODE_OFF;
    }

    // Others
    // controls::ScalerCrop
    const auto& scalerCrop = controls.get<Rectangle>(controls::ScalerCrop).value_or(Rectangle());
    context->zoomRegion = {scalerCrop.x, scalerCrop.y, static_cast<int32_t>(scalerCrop.width),
                           static_cast<int32_t>(scalerCrop.height), context->zoomRegion.ratio};

    // controls::draft::FaceDetectMode
    auto faceMode = controls.get(controls::draft::FaceDetectMode);
    if (faceMode) {
        camera_statistics_face_detect_mode_t fdMode = CAMERA_STATISTICS_FACE_DETECT_MODE_OFF;
        getHalValue(*faceMode, faceDetectModeMap, ARRAY_SIZE(faceDetectModeMap), &fdMode);
        context->mFaceDetectMode = static_cast<uint8_t>(fdMode);
    }

    convertEdgeControls(controls, context);

    convertTonemapControls(controls, context);

    context->mAiqParams.dump();
}

bool ParameterConverter::isAeManual(int cameraId, const ControlList& controls) {
    ActiveSettings& active = activeSettingsFor(cameraId);
    bool aeEnable = controls.get(controls::AeEnable).value_or(!active.aeManual);
    return !aeEnable;
}

int32_t ParameterConverter::afModeToControl(icamera::camera_af_mode_t halMode) {
    int32_t ctrlValue = controls::AfModeAuto;
    getCtlValue(halMode, afModeMap, ARRAY_SIZE(afModeMap), &ctrlValue);
    return ctrlValue;
}

int32_t ParameterConverter::awbModeToControl(icamera::camera_awb_mode_t halMode) {
    int32_t ctrlValue = controls::AwbModeAuto;
    getCtlValue(halMode, awbModeMap, ARRAY_SIZE(awbModeMap), &ctrlValue);
    return ctrlValue;
}

void ParameterConverter::convertFaceParameters(const FaceDetectionResult* faceResult,
                                               const DataContext* context, ControlList& controls) {
    if (faceResult != nullptr &&
        context->mFaceDetectMode ==
            static_cast<uint8_t>(CAMERA_STATISTICS_FACE_DETECT_MODE_SIMPLE)) {
        std::vector<Rectangle> rectangles;
        std::vector<uint8_t> scores;
        for (int i = 0; i < faceResult->ccaFaceState.num_faces; i++) {
            Rectangle rect(
                faceResult->faceRect[i * RECT_SIZE + 0], faceResult->faceRect[i * RECT_SIZE + 1],
                faceResult->faceRect[i * RECT_SIZE + 2], faceResult->faceRect[i * RECT_SIZE + 3]);
            rectangles.push_back(rect);
            scores.push_back(faceResult->faceScores[i]);
        }

        controls.set(controls::draft::FaceDetectFaceRectangles, rectangles);
        controls.set(controls::draft::FaceDetectFaceScores, scores);
    }
}

void ParameterConverter::convertColorCorrectionParameter(const icamera::AiqResult* aiqResult,
                                                         ControlList& controls) {
    std::array<float, 9> correctionMatrix;
    for (size_t i = 0; i < 3; i++) {
        for (size_t j = 0; j < 3; j++) {
            correctionMatrix[i * 3 + j] = aiqResult->mPaResults.color_conversion_matrix[i][j];
        }
    }
    controls.set(controls::ColourCorrectionMatrix, correctionMatrix);

    /* ColourGains is a [Red, Blue] pair; the Gr/Gb components of icamera's
     * internal RGGB gains have no control to report through. */
    std::array<float, 2> correctionGains;
    correctionGains[0] = aiqResult->mPaResults.color_gains.r;
    correctionGains[1] = aiqResult->mPaResults.color_gains.b;
    controls.set(controls::ColourGains, correctionGains);
}

void ParameterConverter::dataContext2Controls(int cameraId, const DataContext* context,
                                              const FaceDetectionResult* faceResult,
                                              const AiqResult* aiqResult, ControlList& controls) {
    if (!(aiqResult && context)) return;

    // AE
    controls.set(controls::ExposureTime,
                 aiqResult->mAeResults.exposures[0].exposure[0].exposure_time_us);
    // set to ANDROID_SENSOR_SENSITIVITY
    controls.set(controls::AnalogueGain,
                 aiqResult->mAeResults.exposures[0].exposure[0].iso);
    controls.set(controls::DigitalGain,
                 aiqResult->mAeResults.exposures[0].exposure[0].digital_gain);

    switch (context->mAiqParams.antibandingMode) {
    case ANTIBANDING_MODE_OFF:
        controls.set(controls::AeFlickerMode, controls::AeFlickerModeOff);
        break;
    case ANTIBANDING_MODE_AUTO:
        controls.set(controls::AeFlickerMode, controls::AeFlickerModeAuto);
        break;
    case ANTIBANDING_MODE_50HZ:
        controls.set(controls::AeFlickerMode, controls::AeFlickerModeManual);
        controls.set(controls::AeFlickerPeriod, FLICKER_50HZ_PERIOD);
        break;
    case ANTIBANDING_MODE_60HZ:
        controls.set(controls::AeFlickerMode, controls::AeFlickerModeManual);
        controls.set(controls::AeFlickerPeriod, FLICKER_60HZ_PERIOD);
        break;
    default:
        break;
    }
    // controls::AeFlickerDetected

    convertColorCorrectionParameter(aiqResult, controls);

    // controls::ColourTemperature

    int32_t awbMode = controls::AwbModeAuto;
    getCtlValue(context->mAiqParams.awbMode, awbModeMap, ARRAY_SIZE(awbModeMap), &awbMode);
    controls.set(controls::AwbMode, awbMode);

    // controls::AfPauseState

    /* libcamera has no LensFocusDistance control; the applied focus
     * distance (diopters) is reported via LensPosition instead, in every AF
     * mode, as its documentation requires. mAfDistanceDiopters is the AIQ
     * result's own current lens position; context->mAiqParams.focusDistance
     * is only ever the last manually-requested target, stale outside of
     * AfModeManual. */
    controls.set(controls::LensPosition, aiqResult->mAfDistanceDiopters);

    // Sensor
    controls.set(controls::FrameDuration, aiqResult->mFrameDuration * 1000); // us -> ns
    // controls::SensorTimestamp: done in shutterReady()
    controls.set(controls::draft::SensorRollingShutterSkew, aiqResult->mFrameDuration);

    Rectangle crop = {context->zoomRegion.left, context->zoomRegion.top,
                      static_cast<uint32_t>(context->zoomRegion.right - context->zoomRegion.left),
                      static_cast<uint32_t>(context->zoomRegion.bottom - context->zoomRegion.top)};
    controls.set(controls::ScalerCrop, crop);

    int32_t testPatternMode = controls::draft::TestPatternModeOff;
    getCtlValue(context->mAiqParams.testPatternMode, testPatternMap, ARRAY_SIZE(testPatternMap),
                &testPatternMode);
    controls.set(controls::draft::TestPatternMode, testPatternMode);

    convertFaceParameters(faceResult, context, controls);
}

void ParameterConverter::dumpControls(const ControlList& controls) {
    if (LogCategory::defaultCategory().severity() > LogSeverity::LogDebug) return;
    const ControlIdMap* idM = controls.idMap();
    const ControlInfoMap* infoM = controls.infoMap();

    if (idM) dumpControlIdMap(*idM);
    if (infoM) dumpControlInfoMap(*infoM);

    LOG(IPU7, Debug) << "count: " << controls.size();
    for (const auto &ctrl : controls) {
        const ControlValue& val = controls.get(ctrl.first);
        LOG(IPU7, Debug) << "    " << ctrl.first << ": " << val.toString();
    }
}

void ParameterConverter::dumpControlInfoMap(const ControlInfoMap& controls) {
    LOG(IPU7, Debug) << "count: " << controls.size();
    for (auto const& ctl : controls) {
        const ControlId* id = ctl.first;
        const ControlInfo& info = ctl.second;

        const ControlValue& defV = info.def();
        LOG(IPU7, Debug) << "    " << id->id() << ": " << id->name() << ": " << info.toString()
                         << ", def " << defV.toString();
        const std::vector<ControlValue>& vals = info.values();
        for (auto const& val : vals) {
            LOG(IPU7, Debug) << "        val: " << val.toString();
        }
    }
}

void ParameterConverter::dumpControlIdMap(const ControlIdMap& ids) {
    LOG(IPU7, Debug) << "count " << ids.size();
    for (auto const& id : ids) {
        unsigned int index = id.first;
        const ControlId* val = id.second;
        const char* type = val->type() == ControlTypeBool ? "bool"
                         : val->type() == ControlTypeByte ? "byte"
                         : val->type() == ControlTypeInteger32 ? "int32"
                         : val->type() == ControlTypeInteger64 ? "int64"
                         : val->type() == ControlTypeFloat ? "float"
                         : val->type() == ControlTypeString ? "string"
                         : val->type() == ControlTypeRectangle ? "rect"
                         : val->type() == ControlTypeSize ? "size"
                         : "none";
        LOG(IPU7, Debug) << "    " << index << ": " << val->id() << ": " << val->name() << ", type "
                         << type;
    }
}

} /* namespace libcamera */
