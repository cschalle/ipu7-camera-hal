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

#include "Camera3AMetadata.h"

#include <libcamera/base/log.h>

#include "ParameterConverter.h"
#include "Utils.h"

namespace libcamera {
LOG_DEFINE_CATEGORY(IPU7MetaData)

Camera3AMetadata::Camera3AMetadata(int cameraId) : mCameraId(cameraId) {
    LOG(IPU7MetaData, Debug) << __func__;

    mAEStateMachine = new AEStateMachine(mCameraId);
    mAFStateMachine = new AFStateMachine(mCameraId);
    mAWBStateMachine = new AWBStateMachine(mCameraId);
}

Camera3AMetadata::~Camera3AMetadata() {
    LOG(IPU7MetaData, Debug) << __func__;

    delete mAEStateMachine;
    delete mAFStateMachine;
    delete mAWBStateMachine;
}

void Camera3AMetadata::process3Astate(const icamera::AiqResult* aiqResult,
                                      const icamera::DataContext* dataContext,
                                      const ControlList& controls, ControlList& metadata) {
    LOG(IPU7MetaData, Debug) << __func__;

    /* libcamera has neither Mode3A, SceneMode, nor a separate AeMode
     * input control; AeEnable alone now decides the AE on/off state. Read
     * back the state ParameterConverter::controls2DataContext() already
     * resolved for this frame (the same DataContext, filled in earlier in
     * the request pipeline) instead of re-deriving it here with a hardcoded
     * fallback that would disagree with it whenever a request omits
     * AeEnable. */
    bool aeEnable = dataContext->mAiqParams.aeMode != icamera::AE_MODE_MANUAL;

    // process AE
    /* controls::AeLocked does not exist in real libcamera, and there is no
     * real input to request a lock through AeEnable/AeMode either, so
     * aeLock is always false (see the AWB block below for the equivalent,
     * output-only AwbLocked). */
    AeControls aeControls = {kAeModeOn, false, controls::draft::AePrecaptureTriggerIdle, 0};

    aeControls.aeMode = aeEnable ? kAeModeOn : kAeModeOff;
    aeControls.aePreCaptureTrigger = controls.get(controls::draft::AePrecaptureTrigger)
                                         .value_or(controls::draft::AePrecaptureTriggerIdle);

    uint8_t aeControlMode = aeEnable ? kControlModeAuto : kControlModeOff;
    mAEStateMachine->processState(aeControlMode, 0, aeControls);
    mAEStateMachine->processResult(aiqResult->mAeResults.exposures[0].converged, metadata);

    // process AF
    uint8_t afTrigger = kAfTriggerNone;
    const auto& trigger = controls.get(controls::AfTrigger);
    if (trigger) afTrigger = *trigger;

    /* As with AE above, a request that omits AfMode means no change; use the
     * mode ParameterConverter already resolved for this frame instead of
     * re-deriving it here with a hardcoded Auto fallback. */
    uint8_t afMode = static_cast<uint8_t>(
        ParameterConverter::afModeToControl(dataContext->mAiqParams.afMode));
    mAFStateMachine->processTriggers(afTrigger, afMode);

    // get AF state
    icamera::camera_af_state_t internalAfState =
        (aiqResult->mAfResults.status == ia_aiq_af_status_local_search)
            ? icamera::AF_STATE_LOCAL_SEARCH
            : (aiqResult->mAfResults.status == ia_aiq_af_status_extended_search)
                  ? icamera::AF_STATE_EXTENDED_SEARCH
                  : ((aiqResult->mAfResults.status == ia_aiq_af_status_success) &&
                     aiqResult->mAfResults.final_lens_position_reached)
                        ? icamera::AF_STATE_SUCCESS
                        : (aiqResult->mAfResults.status == ia_aiq_af_status_fail)
                              ? icamera::AF_STATE_FAIL
                              : icamera::AF_STATE_IDLE;
    bool lensMoving = false;
    if (internalAfState == icamera::AF_STATE_LOCAL_SEARCH ||
        internalAfState == icamera::AF_STATE_EXTENDED_SEARCH) {
        lensMoving = (aiqResult->mAfResults.final_lens_position_reached == false);
    } else if (internalAfState == icamera::AF_STATE_SUCCESS &&
               dataContext->mAiqParams.afMode == icamera::AF_MODE_OFF) {
        /* In manual focus mode, AF_STATE_SUCCESS is set immediately after running algo,
         * but lens is moving and will stop moving in next frame.
         */
        lensMoving = (aiqResult->mLensPosition != aiqResult->mAfResults.next_lens_position);
    }

    mAFStateMachine->processResult(internalAfState, lensMoving, metadata);

    /* controls::AwbLocked documents the same contract as Android's
     * ANDROID_CONTROL_AWB_STATE Locked value, which Android only ever
     * reaches through its own separate ANDROID_CONTROL_AWB_LOCK boolean -- a
     * control real libcamera does not expose. There is currently no input
     * through which an app can request this, so awbLock is always false. */
    AwbControls awbControls = {
        ParameterConverter::awbModeToControl(dataContext->mAiqParams.awbMode), false, 0, 0};

    /* As with AE above, read the AwbMode/AwbEnable state
     * ParameterConverter::controls2DataContext() already resolved for this
     * frame instead of re-deriving it here. */
    bool awbEnable = dataContext->mAiqParams.awbMode != icamera::AWB_MODE_MANUAL_COLOR_TRANSFORM;
    uint8_t awbControlMode = awbEnable ? kAwbControlModeAuto : kAwbControlModeOff;
    mAWBStateMachine->processState(awbControlMode, 0, awbControls);

    // get AWB state
    icamera::camera_awb_state_t awbState =
        (fabs(aiqResult->mAwbResults.distance_from_convergence) < 0.001)
            ? icamera::AWB_STATE_CONVERGED
            : icamera::AWB_STATE_NOT_CONVERGED;
    mAWBStateMachine->processResult(awbState == icamera::AWB_STATE_CONVERGED, metadata);
}

}  // namespace libcamera
