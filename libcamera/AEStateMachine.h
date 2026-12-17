/*
 * Copyright (C) 2024 Intel Corporation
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

#pragma once
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/property_ids.h>

#include "Utils.h"

namespace libcamera {

/* libcamera has no Mode3A master switch or separate AeMode input
 * control; this adapter's own internal state-machine plumbing below uses
 * these purely as its own sentinel values in their place. controlMode is
 * driven from the AeEnable control (see Camera3AMetadata.cpp). */
enum { kControlModeOff = 0, kControlModeAuto = 1 };
enum { kAeModeOff = 0, kAeModeOn = 1 };

/* libcamera's AeState is only Idle/Searching/Converged (tied to
 * ExposureTimeMode/AnalogueGainMode manual/auto, no lock/flash/precapture
 * concept at all) -- a much simpler model than the Android-camera3-style
 * Inactive/Searching/Converged/Locked/FlashRequired/Precapture one this
 * adapter is written against, and it lives in controls::AeState, not
 * controls::draft::AeState. mCurrentAeState below keeps tracking the richer
 * internal model via these sentinels; updateResult() maps it down to a real
 * controls::AeState value when reporting it. */
enum {
    kAeStateInactive = 0,
    kAeStateSearching = 1,
    kAeStateConverged = 2,
    kAeStateLocked = 3,
    kAeStateFlashRequired = 4,
    kAeStatePrecapture = 5,
};

/**
 * \struct AeControls
 *
 * Control Modes saved and passed back to control unit after reading
 *
 */
struct AeControls {
    int32_t aeMode;              /**< AE_MODE */
    bool aeLock;                 /**< AE_LOCK */
    int32_t aePreCaptureTrigger; /**< PRECAPTURE_TRIGGER */
    int32_t evCompensation;      /**< AE_EXPOSURE_COMPENSATION */
};

/**
 * \class AEModeBase
 *
 * Base class for all the Autoexposure modes as defined by the Android
 * camera device V3.x API.
 * Each mode will follow certain state transitions. See documentation for
 * android.control.aeState
 *
 */
class AEModeBase {
 public:
    AEModeBase();
    virtual ~AEModeBase() {}

    virtual int processState(uint8_t controlMode, uint8_t sceneMode,
                             const AeControls& aeControls) = 0;
    virtual int processResult(bool aeConverged, ControlList& controls) = 0;
    void resetState(void);

 protected:
    void updateResult(ControlList& controls);

 protected:
    AeControls mLastAeControls;
    uint8_t mLastControlMode;
    uint8_t mLastSceneMode;
    bool mEvChanged; /**< set and kept to true when ev changes until
                          converged */

    bool mLastAeConvergedFlag;
    uint8_t mAeRunCount;
    uint8_t mAeConvergedCount;
    uint8_t mCurrentAeState;
};

/**
 * \class AEModeAuto
 * Derived class from AEModeBase for Auto mode
 *
 */
class AEModeAuto : public AEModeBase {
 public:
    AEModeAuto();
    virtual int processState(uint8_t controlMode, uint8_t sceneMode, const AeControls& aeControls);
    virtual int processResult(bool aeConverged, ControlList& controls);
};

/**
 * \class AEModeOFF
 * Derived class from AEModeBase for OFF mode
 *
 */
class AEModeOff : public AEModeBase {
 public:
    AEModeOff();
    virtual int processState(uint8_t controlMode, uint8_t sceneMode, const AeControls& aeControls);
    virtual int processResult(bool aeConverged, ControlList& controls);
};

/**
 * \class AEStateMachine
 *
 * This class adapts the Android V3 AE triggers and state transitions to
 * the ones implemented by the Intel AIQ algorithm
 * This class is platform independent. Platform specific behaviors should be
 * implemented in derived classes from this one or from the AEModeBase
 *
 */
class AEStateMachine {
 public:
    AEStateMachine(int cameraId);
    virtual ~AEStateMachine();

    int processState(uint8_t controlMode, uint8_t sceneMode, const AeControls& aeControls);

    int processResult(bool aeConverged, ControlList& controls);

 private:
    // prevent copy constructor and assignment operator
    DISALLOW_COPY_AND_ASSIGN(AEStateMachine);

 private: /* members*/
    int mCameraId;
    AeControls mLastAeControls;
    uint8_t mLastControlMode;
    uint8_t mLastSceneMode;

    AEModeBase* mCurrentAeMode;

    AEModeOff mOffMode;
    AEModeAuto mAutoMode;
};

}  // namespace libcamera
