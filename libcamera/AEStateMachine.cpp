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

#include "AEStateMachine.h"

#include <libcamera/base/log.h>

#include "Errors.h"
#include "Utils.h"

namespace libcamera {
LOG_DECLARE_CATEGORY(IPU7MetaData)

AEStateMachine::AEStateMachine(int cameraId) : mCameraId(cameraId), mCurrentAeMode(NULL) {
    LOG(IPU7MetaData, Debug) << "id" << mCameraId << " " << __func__;
    mCurrentAeMode = &mAutoMode;
    CLEAR(mLastAeControls);
}

AEStateMachine::~AEStateMachine() {
    LOG(IPU7MetaData, Debug) << "id" << mCameraId << " " << __func__;
}

/**
 * Process states in input stage before the AE is run.
 * It is initializing the current state if input
 * parameters have an influence.
 *
 * \param[IN] controlMode: control.controlMode
 * \param[IN] sceneMode: control.sceneMode
 * \param[IN] aeControls: set of control.<ae>
 */
int AEStateMachine::processState(uint8_t controlMode, uint8_t sceneMode,
                                      const AeControls& aeControls) {
    if (controlMode == kControlModeOff) {
        LOG(IPU7MetaData, Debug) << " Set AE offMode";
        mCurrentAeMode = &mOffMode;
    } else {
        // kControlModeAuto
        if (aeControls.aeMode == kAeModeOff) {
            LOG(IPU7MetaData, Debug) << " Set AE offMode with AE mode " << aeControls.aeMode;
            mCurrentAeMode = &mOffMode;
        } else {
            LOG(IPU7MetaData, Debug) << " Set AE autoMode with AE mode " << aeControls.aeMode;
            mCurrentAeMode = &mAutoMode;
        }
    }

    mLastAeControls = aeControls;
    mLastSceneMode = sceneMode;
    mLastControlMode = controlMode;

    return mCurrentAeMode->processState(controlMode, sceneMode, aeControls);
}

/**
 * Process results and define output state after the AE is run
 *
 * \param[IN] aeConverged: from the ae result
 * \param[IN] results: cameraMetadata to write dynamic tags.
 */
int AEStateMachine::processResult(bool aeConverged, ControlList& metadata) {
    return mCurrentAeMode->processResult(aeConverged, metadata);
}

/******************************************************************************
 * AE MODE   -  BASE
 ******************************************************************************/
AEModeBase::AEModeBase()
        : mLastControlMode(0),
          mLastSceneMode(0),
          mEvChanged(false),
          mLastAeConvergedFlag(false),
          mAeRunCount(0),
          mAeConvergedCount(0),
          mCurrentAeState(0) {
    CLEAR(mLastAeControls);
}

void AEModeBase::updateResult(ControlList& metadata) {
    /* libcamera has no AeMode or AeLocked control to report through;
     * AeEnable is reported back implicitly by the AE state reported
     * below. */
    metadata.set(controls::draft::AePrecaptureTrigger, mLastAeControls.aePreCaptureTrigger);

    /* Map the richer internal state (see AEStateMachine.h) down onto
     * libcamera's 3-value controls::AeState. */
    int32_t realAeState;
    switch (mCurrentAeState) {
    case kAeStateSearching:
    case kAeStatePrecapture:
        realAeState = controls::AeStateSearching;
        break;
    case kAeStateConverged:
    case kAeStateLocked:
    case kAeStateFlashRequired:
        realAeState = controls::AeStateConverged;
        break;
    default:
        realAeState = controls::AeStateIdle;
        break;
    }
    metadata.set(controls::AeState, realAeState);
}

void AEModeBase::resetState() {
    mCurrentAeState = kAeStateInactive;
    mLastAeConvergedFlag = false;
    mAeRunCount = 0;
    mAeConvergedCount = 0;
}

/******************************************************************************
 * AE MODE   -  OFF
 ******************************************************************************/

AEModeOff::AEModeOff() : AEModeBase() {}

int AEModeOff::processState(uint8_t controlMode, uint8_t sceneMode,
                                 const AeControls& aeControls) {
    LOG(IPU7MetaData, Debug) << __func__;
    mLastAeControls = aeControls;
    mLastSceneMode = sceneMode;
    mLastControlMode = controlMode;

    if (controlMode == kControlModeOff || aeControls.aeMode == kAeModeOff) {
        resetState();
    } else {
        LOG(IPU7MetaData, Error) << "AE State machine should not be OFF! - Fix bug";
        return icamera::UNKNOWN_ERROR;
    }

    return icamera::OK;
}

int AEModeOff::processResult(bool aeConverged, ControlList& metadata) {
    UNUSED(aeConverged);
    LOG(IPU7MetaData, Debug) << __func__;
    updateResult(metadata);

    return icamera::OK;
}

/******************************************************************************
 * AE MODE   -  AUTO
 ******************************************************************************/

AEModeAuto::AEModeAuto() : AEModeBase() {}

int AEModeAuto::processState(uint8_t controlMode, uint8_t sceneMode,
                                  const AeControls& aeControls) {
    if (controlMode != mLastControlMode) {
        LOG(IPU7MetaData, Debug) << "control mode has changed " << controlMode;
        resetState();
    }
    if (aeControls.aeLock == true) {
        // If ev compensation changes, we have to let the AE run until
        // convergence. Thus we need to figure out changes in compensation and
        // only change the state immediately to locked,
        // IF the EV did not change.
        mEvChanged = (mLastAeControls.evCompensation != aeControls.evCompensation) ? true : false;

        if (!mEvChanged) mCurrentAeState = kAeStateLocked;
    } else if (aeControls.aeMode != mLastAeControls.aeMode) {
        /* libcamera has no SceneMode, so a scene-mode change can no
         * longer be a reason to reset state here. */
        resetState();
    } else {
        switch (mCurrentAeState) {
            case kAeStateLocked:
                mCurrentAeState = kAeStateInactive;
                break;
            case kAeStateSearching:
            case kAeStateInactive:
            case kAeStateConverged:
            case kAeStateFlashRequired:
            case kAeStatePrecapture:
                if (aeControls.aePreCaptureTrigger == controls::draft::AePrecaptureTriggerStart)
                    mCurrentAeState = kAeStatePrecapture;

                if (aeControls.aePreCaptureTrigger == controls::draft::AePrecaptureTriggerCancel)
                    mCurrentAeState = kAeStateInactive;
                break;
            default:
                LOG(IPU7MetaData, Error) << "Invalid AE state!, State set to INACTIVE";
                mCurrentAeState = kAeStateInactive;
                break;
        }
    }
    mLastAeControls = aeControls;
    mLastSceneMode = sceneMode;
    mLastControlMode = controlMode;

    return icamera::OK;
}

int AEModeAuto::processResult(bool aeConverged, ControlList& metadata) {
    uint8_t aeState = mCurrentAeState;
    switch (mCurrentAeState) {
        case kAeStateLocked:
            // do nothing
            break;
        case kAeStateSearching:
        case kAeStateInactive:
        case kAeStateConverged:
        case kAeStateFlashRequired:
        case kAeStatePrecapture:
            if (aeConverged) {
                mEvChanged = false;  // converged -> reset
                if (mLastAeControls.aeLock) {
                    mCurrentAeState = kAeStateLocked;
                } else {
                    mCurrentAeState = kAeStateConverged;
                }
            }

            if (mCurrentAeState != kAeStatePrecapture && !aeConverged) {
                mCurrentAeState = kAeStateSearching;
            }
            break;
        default:
            LOG(IPU7MetaData, Error) << "Invalid AE state!, State set to INACTIVE";
            mCurrentAeState = kAeStateInactive;
            break;
    }

    if (aeConverged) {
        if (mLastAeConvergedFlag == true) {
            mAeConvergedCount++;
            LOG(IPU7MetaData, Debug)
                << "AE converged for " << std::to_string(mAeConvergedCount) << " frames";
        } else {
            mAeConvergedCount = 1;
            LOG(IPU7MetaData, Debug) << "AE converging -> converged, after running AE for "
                                     << std::to_string(mAeRunCount) << " times";
        }
    } else {
        if (mLastAeConvergedFlag == true) {
            mAeRunCount = 1;
            mAeConvergedCount = 0;
        } else {
            mAeRunCount++;
            LOG(IPU7MetaData, Debug)
                << "AE converging for " << std::to_string(mAeRunCount) << " frames";
        }
    }
    mLastAeConvergedFlag = aeConverged;

    updateResult(metadata);

    if (aeState != mCurrentAeState || aeConverged != mLastAeConvergedFlag) {
        LOG(IPU7MetaData, Debug) << "AE state has changed " << aeState << " -> " << mCurrentAeState
                                 << " and ae converged has changed " << mLastAeConvergedFlag
                                 << " -> " << aeConverged;
    }
    return icamera::OK;
}

}  // namespace libcamera
