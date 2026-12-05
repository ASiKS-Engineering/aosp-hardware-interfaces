/*
 * Copyright (C) 2026 ASiKS-Engineering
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

#ifndef HARDWARE_INTERFACES_CAMERA_DEVICE_DEFAULT_V4L2MEDIAPIPELINE_H_
#define HARDWARE_INTERFACES_CAMERA_DEVICE_DEFAULT_V4L2MEDIAPIPELINE_H_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace android {
namespace hardware {
namespace camera {
namespace device {
namespace implementation {

// Support for media-controller centric capture nodes (V4L2_CAP_IO_MC), e.g. the Raspberry Pi 5
// rp1-cfe CSI-2 receiver with a GMSL deserializer/serializer/sensor chain in front of it.
//
// Such nodes cannot be used like a UVC camera: frame sizes and rates come from the sensor
// subdevice, the link CSI-2 receiver -> video node has to be enabled and the format has to be
// set on every subdevice pad of the chain before streaming. Only sensors that deliver YUV
// (MEDIA_BUS_FMT_UYVY8_1X16) are exposed; Bayer sensors stay with libcamera.
class V4l2MediaPipeline {
  public:
    struct Size {
        uint32_t width;
        uint32_t height;
    };

    // Returns the pipeline feeding the capture node |videoFd|, or nothing if |videoFd| is not a
    // media-controller node, or its source is not a YUV sensor.
    static std::optional<V4l2MediaPipeline> fromVideoNode(int videoFd);

    // Frame sizes offered by the sensor (UYVY8_1X16), largest first.
    std::vector<Size> frameSizes() const;

    // Frame rate (fps) of the sensor for |size|, 0 if unknown.
    double frameRate(const Size& size) const;

    // Enables the receiver -> video node link and sets |size| / UYVY8_1X16 on every pad of the
    // chain. Must be called before VIDIOC_S_FMT on the video node.
    bool configure(const Size& size) const;

    // Human readable description, e.g. "isx031 6-001a" (name of the sensor entity).
    const std::string& sensorName() const { return mSensorName; }

  private:
    struct Element {
        uint32_t entityId;
        std::string name;
        std::string subdevPath;
        int32_t sinkPad;    // pad index, -1 for the sensor
        int32_t sourcePad;  // pad index
    };

    std::string mMediaPath;
    // Receiver -> video node link (pad indices of the receiver entity and the video entity).
    uint32_t mReceiverEntity = 0;
    uint32_t mReceiverSourcePad = 0;
    uint32_t mVideoEntity = 0;
    uint32_t mVideoSinkPad = 0;
    // Chain from the sensor (first element) to the CSI-2 receiver (last element).
    std::vector<Element> mChain;
    std::string mSensorName;
};

}  // namespace implementation
}  // namespace device
}  // namespace camera
}  // namespace hardware
}  // namespace android

#endif  // HARDWARE_INTERFACES_CAMERA_DEVICE_DEFAULT_V4L2MEDIAPIPELINE_H_
