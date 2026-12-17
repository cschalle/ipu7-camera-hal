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

#include "AFStateMachine.h"

#include <libcamera/base/log.h>

namespace libcamera {
LOG_DECLARE_CATEGORY(IPU7MetaData)
/**
 * AF timeouts. Together these will make:
 * timeout if: [MIN_AF_TIMEOUT - MAX_AF_FRAME_COUNT_TIMEOUT - MAX_AF_TIMEOUT]
 * which translates to 2-4 seconds with the current values. Actual timeout value
 * will depend on the FPS. E.g. >30FPS = 2s, 20FPS = 3s, <15FPS = 4s.
 */

/**
 * MAX_AF_TIMEOUT
 * Maximum time we allow the AF to iterate without a result.
 * This timeout is the last resort, for very low FPS operation.
 * Units are in microseconds.
 * 4 seconds is a compromise between CTS & ITS. ITS allows for 10 seconds for
 * 3A convergence. CTS1 allows only 5, but it doesn't require convergence, just
 * a conclusion. We reserve one second for latencies to be safe. This makes the
 * timeout 5 (cts1) - 1 (latency safety) = 4 seconds = 4000000us.
 */
static const long int MAX_AF_TIMEOUT = 4000000;  // 4 seconds

/**
 * MIN_AF_TIMEOUT
 * For very high FPS use cases, we want to anyway allow some time for moving the
 * lens.
 */
static const long int MIN_AF_TIMEOUT = 2000000;  // 2 seconds

/**
 * MAX_AF_FRAME_COUNT_TIMEOUT
 * Maximum time we allow the AF to iterate without a result.
 * Based on frames, as the AF algorithm itself needs frames for its operation,
 * not just time, and the FPS varies.
 * This is the timeout for normal operation, and translates to 2 seconds
 * if FPS is 30.
 */
static const int MAX_AF_FRAME_COUNT_TIMEOUT = 60;  // 2 seconds if 30fps

AFStateMachine::AFStateMachine(int cameraId) : mCameraId(cameraId) {
    LOG(IPU7MetaData, Debug) << "id" << mCameraId << " " << __func__;
    mCurrentAfMode = &mAutoMode;
    mLastAfControls = {controls::AfModeAuto, kAfTriggerNone};
}

AFStateMachine::~AFStateMachine() {
    LOG(IPU7MetaData, Debug) << "id" << mCameraId << " " << __func__;
}

int AFStateMachine::processTriggers(uint8_t afTrigger, uint8_t afMode) {
    if (afMode != mLastAfControls.afMode) {
        LOG(IPU7MetaData, Debug) << "Change of AF mode from " << mLastAfControls.afMode << " to "
                                 << afMode;
        /* Real AfMode has only Manual/Auto/Continuous (no Macro, and no
         * Video/Picture split for continuous); both HAL cases already routed
         * to the same state here, so collapsing them is a no-op. */
        switch (afMode) {
            case controls::AfModeAuto:
                mCurrentAfMode = &mAutoMode;
                break;
            case controls::AfModeContinuous:
                mCurrentAfMode = &mContinuousPictureMode;
                break;
            case controls::AfModeManual:
                mCurrentAfMode = &mOffMode;
                break;
            default:
                LOG(IPU7MetaData, Error) << "INVALID AF mode requested defaulting to AUTO";
                mCurrentAfMode = &mAutoMode;
                break;
        }
        mCurrentAfMode->resetState();
    }
    mLastAfControls.afTrigger = afTrigger;
    mLastAfControls.afMode = afMode;
    LOG(IPU7MetaData, Debug) << __func__ << ": afMode " << mLastAfControls.afMode;

    return mCurrentAfMode->processTriggers(afTrigger, afMode);
}

int AFStateMachine::processResult(int internalAfState, bool lensMoving,
                                       ControlList& controls) {
    return mCurrentAfMode->processResult(internalAfState, lensMoving, controls);
}

/******************************************************************************
 * AF MODE   -  BASE
 ******************************************************************************/
AFModeBase::AFModeBase()
        : mLastAfControls{controls::AfModeAuto, kAfTriggerNone},
          mCurrentAfState(controls::AfStateIdle),
          mLensState(false),
          mLastActiveTriggerTime(0),
          mFramesSinceTrigger(0) {}

/**
 * processTriggers
 *
 * This method is called BEFORE auto focus algorithm has RUN
 * Input parameters are pre-filled by the Intel3APlus::fillAfInputParams()
 * by parsing the request settings.
 * Other parameters from the capture request settings not filled in the input
 * params structure is passed as argument
 */
int AFModeBase::processTriggers(uint8_t afTrigger, uint8_t afMode) {
    LOG(IPU7MetaData, Debug) << __func__;

    if (afTrigger == controls::AfTriggerStart) {
        resetTrigger(icamera::CameraUtils::systemTime() / 1000);
        LOG(IPU7MetaData, Info) << "AF TRIGGER START";
    } else if (afTrigger == controls::AfTriggerCancel) {
        LOG(IPU7MetaData, Info) << "AF TRIGGER CANCEL";
        resetTrigger(0);
    }
    mLastAfControls.afTrigger = afTrigger;
    mLastAfControls.afMode = afMode;

    return 0;
}

void AFModeBase::updateResult(ControlList& controls) {
    LOG(IPU7MetaData, Debug) << __func__ << ": afMode = " << mLastAfControls.afMode
                             << " state = " << mCurrentAfState
                             << " lens state = " << mLensState;

    controls.set(controls::AfMode, mLastAfControls.afMode);
    /* kAfTriggerNone is an internal sentinel, not an AfTrigger value; only
     * echo back a trigger the app actually sent. */
    if (mLastAfControls.afTrigger == controls::AfTriggerStart ||
        mLastAfControls.afTrigger == controls::AfTriggerCancel) {
        controls.set(controls::AfTrigger, mLastAfControls.afTrigger);
    }
    controls.set(controls::AfState, mCurrentAfState);
    /* libcamera has no LensState control to report through. */
}

void AFModeBase::resetTrigger(usecs_t triggerTime) {
    mLastActiveTriggerTime = triggerTime;
    mFramesSinceTrigger = 0;
}

void AFModeBase::resetState() {
    mCurrentAfState = controls::AfStateIdle;
}

void AFModeBase::checkIfFocusTimeout() {
    // give up if AF was iterating for too long
    if (mLastActiveTriggerTime != 0) {
        mFramesSinceTrigger++;
        usecs_t now = icamera::CameraUtils::systemTime() / 1000;
        usecs_t timeSinceTriggered = now - mLastActiveTriggerTime;
        if (mCurrentAfState != controls::AfStateFocused) {
            /**
             * Timeout IF either time has passed beyond MAX_AF_TIMEOUT
             *                         OR
             * Enough frames have been processed and time has passed beyond
             * MIN_AF_TIMEOUT
             */
            if (timeSinceTriggered > MAX_AF_TIMEOUT ||
                (mFramesSinceTrigger > MAX_AF_FRAME_COUNT_TIMEOUT &&
                 timeSinceTriggered > MIN_AF_TIMEOUT)) {
                resetTrigger(0);
                mCurrentAfState = controls::AfStateFailed;
            }
        }
    }
}

/******************************************************************************
 * AF MODE   -  OFF
 ******************************************************************************/

AFModeOff::AFModeOff() : AFModeBase() {}

int AFModeOff::processTriggers(uint8_t afTrigger, uint8_t afMode) {
    LOG(IPU7MetaData, Debug) << __func__;

    mLastAfControls.afTrigger = afTrigger;
    mLastAfControls.afMode = afMode;

    return 0;
}

int AFModeOff::processResult(int internalAfState, bool lensMoving, ControlList& controls) {
    UNUSED(internalAfState);
    LOG(IPU7MetaData, Debug) << __func__;

    mCurrentAfState = controls::AfStateIdle;
    mLensState = lensMoving;
    updateResult(controls);

    return 0;
}

/******************************************************************************
 * AF MODE   -  AUTO
 ******************************************************************************/

AFModeAuto::AFModeAuto() : AFModeBase() {}

int AFModeAuto::processTriggers(uint8_t afTrigger, uint8_t afMode) {
    LOG(IPU7MetaData, Debug) << __func__ << " afMode: " << afMode << " trigger " << afTrigger;

    AFModeBase::processTriggers(afTrigger, afMode);

    // Override AF state if we just got an AF TRIGGER Start
    // This is only valid for the AUTO/MACRO state machine
    if (mLastAfControls.afTrigger == controls::AfTriggerStart) {
        mCurrentAfState = controls::AfStateScanning;
        LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state ACTIVE_SCAN (trigger start)";
    } else if (mLastAfControls.afTrigger == controls::AfTriggerCancel) {
        mCurrentAfState = controls::AfStateIdle;
        LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state INACTIVE (trigger cancel)";
    }

    return 0;
}

int AFModeAuto::processResult(int internalAfState, bool lensMoving, ControlList& controls) {
    mLensState = lensMoving;
    if (mLastActiveTriggerTime != 0) {
        switch (internalAfState) {
            case icamera::AF_STATE_LOCAL_SEARCH:
            case icamera::AF_STATE_EXTENDED_SEARCH:
                LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state SCANNING";
                break;
            case icamera::AF_STATE_SUCCESS:
                mCurrentAfState = controls::AfStateFocused;
                resetTrigger(0);
                LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state FOCUSED_LOCKED";
                break;
            case icamera::AF_STATE_FAIL:
                mCurrentAfState = controls::AfStateFailed;
                resetTrigger(0);
                LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state FAILED";
                break;
            case icamera::AF_STATE_IDLE:
            default:
                LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state IDLE";
                break;
        }
    }

    checkIfFocusTimeout();
    updateResult(controls);

    return 0;
}

/******************************************************************************
 * AF MODE   -  CONTINUOUS PICTURE
 ******************************************************************************/

AFModeContinuousPicture::AFModeContinuousPicture() : AFModeBase() {
    mCurrentAfState = controls::AfStateScanning;
}

int AFModeContinuousPicture::processTriggers(uint8_t afTrigger, uint8_t afMode) {
    LOG(IPU7MetaData, Debug) << __func__ << " afMode " << afMode << " trigger " << afTrigger;

    /* AfTrigger is documented as ignored while AfMode is Continuous: unlike
     * Auto mode, a scan here starts and ends on its own. */
    mLastAfControls.afTrigger = afTrigger;
    mLastAfControls.afMode = afMode;

    return 0;
}

int AFModeContinuousPicture::processResult(int internalAfState, bool lensMoving,
                                                ControlList& controls) {
    mLensState = lensMoving;
    /* Continuous mode has no lock to hold: a scan can start again on its
     * own at any time, including right after a Focused or Failed result, so
     * every internalAfState is followed here regardless of the current
     * state. */
    switch (internalAfState) {
        case icamera::AF_STATE_LOCAL_SEARCH:
        case icamera::AF_STATE_EXTENDED_SEARCH:
            LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state SCANNING";
            mCurrentAfState = controls::AfStateScanning;
            break;
        case icamera::AF_STATE_SUCCESS:
            mCurrentAfState = controls::AfStateFocused;
            LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state FOCUSED";
            if (mLastActiveTriggerTime != 0) resetTrigger(0);
            break;
        case icamera::AF_STATE_FAIL:
            mCurrentAfState = controls::AfStateFailed;
            LOG(IPU7MetaData, Debug) << __PRETTY_FUNCTION__ << " AF state FAILED";
            if (mLastActiveTriggerTime != 0) resetTrigger(0);
            break;
        case icamera::AF_STATE_IDLE:
        default:
            break;
    }

    checkIfFocusTimeout();
    updateResult(controls);

    return 0;
}

}  // namespace libcamera
