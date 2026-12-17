#!/bin/sh
# SPDX-License-Identifier: CC0-1.0
#
# Build and link the IPU7 pipeline handler in the checkout specified by
# LIBCAMERA_DIR. Generate the IPA interfaces and proxy sources required by
# the handler.
#
# The separate ipa_ipu7/ipa_ipu7_igpu IPA modules, loaded independently at
# runtime, are out of scope for this check.
#
# Expects:
#   HAL_DIR        this repo's checkout, with camhalipu75xa_static already
#                  built into $HAL_DIR/build (see build-tests.yml's
#                  "Build the HAL's camhalipu75xa static library" step)
#   BINS_DIR       intel/ipu7-camera-bins checkout
#   LIBCAMERA_DIR  a libcamera checkout to build against

set -eu

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
HAL_DIR=${HAL_DIR:-$(cd "$SCRIPT_DIR/.." && pwd)}
BINS_DIR=${BINS_DIR:?BINS_DIR must point at an ipu7-camera-bins checkout}
LIBCAMERA_DIR=${LIBCAMERA_DIR:?LIBCAMERA_DIR must point at a libcamera checkout}

PIPELINE_DIR="$LIBCAMERA_DIR/src/libcamera/pipeline/ipu7"
rm -rf "$PIPELINE_DIR"
mkdir -p "$PIPELINE_DIR/ipa/client"

cp "$HAL_DIR"/libcamera/*.cpp "$HAL_DIR"/libcamera/*.h "$PIPELINE_DIR/"
cp "$HAL_DIR"/libcamera/ipa/client/*.cpp "$HAL_DIR"/libcamera/ipa/client/*.h "$PIPELINE_DIR/ipa/client/"
cp "$HAL_DIR"/libcamera/ipa/IPCCca.cpp "$HAL_DIR"/libcamera/ipa/IPCCca.h "$PIPELINE_DIR/ipa/"

# ipa/client/CcaClient.cpp is icamera::IntelCca reimplemented for the
# out-of-process IPA model; $HAL_DIR/build/ipu75xa.a already has its own
# icamera::IntelCca (modules/algowrapper/IntelCca.cpp, built for the
# in-process GStreamer/icamerasrc consumer), so linking both is a multiple-
# definition error. Dropping that member leaves the rest of ipu75xa.a's
# other objects that call into IntelCca:: (AiqCore.cpp, Intel3AParameter.cpp,
# ...) to resolve against CcaClient.cpp's definitions instead.
ar d "$HAL_DIR/build/ipu75xa.a" IntelCca.cpp.o

sed -e "s|@HAL_ROOT@|$HAL_DIR|g" -e "s|@BINS_ROOT@|$BINS_DIR|g" \
    "$SCRIPT_DIR/meson/pipeline-ipu7.build.in" > "$PIPELINE_DIR/meson.build"

# Register ipu7 so Meson accepts -Dpipelines=ipu7.
sed -i "s/'ipu3',/'ipu3', 'ipu7',/" "$LIBCAMERA_DIR/meson_options.txt"

cd "$LIBCAMERA_DIR"
# -Dipas=: the "ipas" option defaults to every registered choice, and
# src/ipa/meson.build subdir()s into any pipeline name also listed there --
# this job only validates the pipeline handler itself (see above), not the
# separate ipa_ipu7/ipa_ipu7_igpu modules, so leave it empty.
meson setup build -Dpipelines=ipu7 -Dipas= -Dgstreamer=disabled -Dqcam=disabled \
    -Dpycamera=disabled -Dtest=false -Ddocumentation=disabled -Dlc-compliance=disabled \
    -Dv4l2=false
ninja -C build
