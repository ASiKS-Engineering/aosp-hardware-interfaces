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

#define LOG_TAG "ExtCamMediaPipeline"
// #define LOG_NDEBUG 0
#include <log/log.h>

#include "V4l2MediaPipeline.h"

#include <android-base/unique_fd.h>
#include <dirent.h>
#include <fcntl.h>
#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstring>

namespace android {
namespace hardware {
namespace camera {
namespace device {
namespace implementation {

using ::android::base::unique_fd;

namespace {

constexpr uint32_t kMbusCode = MEDIA_BUS_FMT_UYVY8_1X16;
constexpr size_t kMaxChainLength = 8;

struct Topology {
    std::vector<media_v2_entity> entities;
    std::vector<media_v2_interface> interfaces;
    std::vector<media_v2_pad> pads;
    std::vector<media_v2_link> links;

    const media_v2_pad* pad(uint32_t id) const {
        for (const auto& p : pads) {
            if (p.id == id) return &p;
        }
        return nullptr;
    }
    const media_v2_pad* pad(uint32_t entityId, uint32_t index) const {
        for (const auto& p : pads) {
            if (p.entity_id == entityId && p.index == index) return &p;
        }
        return nullptr;
    }
    const media_v2_entity* entity(uint32_t id) const {
        for (const auto& e : entities) {
            if (e.id == id) return &e;
        }
        return nullptr;
    }
    std::vector<const media_v2_pad*> padsOf(uint32_t entityId, uint32_t flag) const {
        std::vector<const media_v2_pad*> out;
        for (const auto& p : pads) {
            if (p.entity_id == entityId && (p.flags & flag)) out.push_back(&p);
        }
        std::sort(out.begin(), out.end(),
                  [](const auto* a, const auto* b) { return a->index < b->index; });
        return out;
    }
    // Data links ending in |padId|, enabled ones first.
    std::vector<const media_v2_link*> linksTo(uint32_t padId) const {
        std::vector<const media_v2_link*> out;
        for (const auto& l : links) {
            if ((l.flags & MEDIA_LNK_FL_LINK_TYPE) == MEDIA_LNK_FL_DATA_LINK && l.sink_id == padId) {
                out.push_back(&l);
            }
        }
        std::stable_sort(out.begin(), out.end(), [](const auto* a, const auto* b) {
            return (a->flags & MEDIA_LNK_FL_ENABLED) > (b->flags & MEDIA_LNK_FL_ENABLED);
        });
        return out;
    }
    const media_v2_link* enabledLinkTo(uint32_t padId) const {
        auto l = linksTo(padId);
        return (!l.empty() && (l[0]->flags & MEDIA_LNK_FL_ENABLED)) ? l[0] : nullptr;
    }
    // Device node (major, minor) of the interface of |type| linked to |entityId|.
    const media_v2_interface* interfaceOf(uint32_t entityId, uint32_t type) const {
        for (const auto& l : links) {
            if ((l.flags & MEDIA_LNK_FL_LINK_TYPE) != MEDIA_LNK_FL_INTERFACE_LINK ||
                l.sink_id != entityId) {
                continue;
            }
            for (const auto& i : interfaces) {
                if (i.id == l.source_id && i.intf_type == type) return &i;
            }
        }
        return nullptr;
    }
};

bool loadTopology(int mediaFd, Topology* t) {
    for (int attempt = 0; attempt < 3; ++attempt) {
        media_v2_topology topo{};
        if (TEMP_FAILURE_RETRY(ioctl(mediaFd, MEDIA_IOC_G_TOPOLOGY, &topo)) < 0) {
            return false;
        }
        t->entities.resize(topo.num_entities);
        t->interfaces.resize(topo.num_interfaces);
        t->pads.resize(topo.num_pads);
        t->links.resize(topo.num_links);
        const uint64_t version = topo.topology_version;
        topo.ptr_entities = reinterpret_cast<uintptr_t>(t->entities.data());
        topo.ptr_interfaces = reinterpret_cast<uintptr_t>(t->interfaces.data());
        topo.ptr_pads = reinterpret_cast<uintptr_t>(t->pads.data());
        topo.ptr_links = reinterpret_cast<uintptr_t>(t->links.data());
        if (TEMP_FAILURE_RETRY(ioctl(mediaFd, MEDIA_IOC_G_TOPOLOGY, &topo)) < 0) {
            return false;
        }
        if (topo.topology_version == version) {
            return true;
        }
        // The graph changed between the two calls (e.g. a subdevice was bound): retry.
    }
    return false;
}

// Finds /dev/<prefix>N with the given character device number.
std::string findDevNode(const char* prefix, uint32_t devMajor, uint32_t devMinor) {
    std::string result;
    DIR* dir = opendir("/dev");
    if (dir == nullptr) return result;
    const size_t prefixLen = strlen(prefix);
    while (struct dirent* de = readdir(dir)) {
        if (strncmp(de->d_name, prefix, prefixLen) != 0) continue;
        std::string path = std::string("/dev/") + de->d_name;
        struct stat st {};
        if (stat(path.c_str(), &st) == 0 && S_ISCHR(st.st_mode) && major(st.st_rdev) == devMajor &&
            minor(st.st_rdev) == devMinor) {
            result = path;
            break;
        }
    }
    closedir(dir);
    return result;
}

std::vector<std::string> listMediaDevices() {
    std::vector<std::string> result;
    DIR* dir = opendir("/dev");
    if (dir == nullptr) return result;
    while (struct dirent* de = readdir(dir)) {
        if (strncmp(de->d_name, "media", 5) == 0 && isdigit(de->d_name[5])) {
            result.push_back(std::string("/dev/") + de->d_name);
        }
    }
    closedir(dir);
    std::sort(result.begin(), result.end());
    return result;
}

std::string subdevPathOf(const Topology& t, uint32_t entityId) {
    const media_v2_interface* intf = t.interfaceOf(entityId, MEDIA_INTF_T_V4L_SUBDEV);
    if (intf == nullptr) return {};
    return findDevNode("v4l-subdev", intf->devnode.major, intf->devnode.minor);
}

bool sensorOffersCode(const std::string& subdevPath, uint32_t pad) {
    unique_fd fd(::open(subdevPath.c_str(), O_RDWR));
    if (fd.get() < 0) return false;
    for (uint32_t index = 0; index < 64; ++index) {
        v4l2_subdev_mbus_code_enum code{};
        code.pad = pad;
        code.index = index;
        code.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        if (TEMP_FAILURE_RETRY(ioctl(fd.get(), VIDIOC_SUBDEV_ENUM_MBUS_CODE, &code)) < 0) break;
        if (code.code == kMbusCode) return true;
    }
    return false;
}

bool setPadFormat(int fd, uint32_t pad, const V4l2MediaPipeline::Size& size) {
    v4l2_subdev_format fmt{};
    fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    fmt.pad = pad;
    fmt.format.width = size.width;
    fmt.format.height = size.height;
    fmt.format.code = kMbusCode;
    fmt.format.field = V4L2_FIELD_NONE;
    if (TEMP_FAILURE_RETRY(ioctl(fd, VIDIOC_SUBDEV_S_FMT, &fmt)) < 0) {
        return false;
    }
    return fmt.format.width == size.width && fmt.format.height == size.height &&
           fmt.format.code == kMbusCode;
}

bool padFormatMatches(int fd, uint32_t pad, const V4l2MediaPipeline::Size& size) {
    v4l2_subdev_format fmt{};
    fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    fmt.pad = pad;
    if (TEMP_FAILURE_RETRY(ioctl(fd, VIDIOC_SUBDEV_G_FMT, &fmt)) < 0) {
        return false;
    }
    return fmt.format.width == size.width && fmt.format.height == size.height &&
           fmt.format.code == kMbusCode;
}

}  // namespace

std::optional<V4l2MediaPipeline> V4l2MediaPipeline::fromVideoNode(int videoFd) {
    v4l2_capability cap{};
    if (TEMP_FAILURE_RETRY(ioctl(videoFd, VIDIOC_QUERYCAP, &cap)) < 0) {
        return std::nullopt;
    }
    const uint32_t caps =
            (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_IO_MC)) {
        return std::nullopt;  // Classic video node (UVC, analog capture): nothing to do.
    }

    struct stat st {};
    if (fstat(videoFd, &st) != 0) {
        return std::nullopt;
    }

    for (const auto& mediaPath : listMediaDevices()) {
        unique_fd mediaFd(::open(mediaPath.c_str(), O_RDWR));
        if (mediaFd.get() < 0) continue;
        Topology t;
        if (!loadTopology(mediaFd.get(), &t)) continue;

        // Video entity of |videoFd|.
        const media_v2_interface* videoIntf = nullptr;
        for (const auto& intf : t.interfaces) {
            if (intf.intf_type == MEDIA_INTF_T_V4L_VIDEO &&
                intf.devnode.major == major(st.st_rdev) &&
                intf.devnode.minor == minor(st.st_rdev)) {
                videoIntf = &intf;
                break;
            }
        }
        if (videoIntf == nullptr) continue;

        uint32_t videoEntity = 0;
        for (const auto& l : t.links) {
            if ((l.flags & MEDIA_LNK_FL_LINK_TYPE) == MEDIA_LNK_FL_INTERFACE_LINK &&
                l.source_id == videoIntf->id) {
                videoEntity = l.sink_id;
                break;
            }
        }
        auto videoSinks = t.padsOf(videoEntity, MEDIA_PAD_FL_SINK);
        if (videoSinks.empty()) return std::nullopt;

        // Receiver (CSI-2 subdevice) feeding the video node. The link may still be disabled.
        auto inLinks = t.linksTo(videoSinks[0]->id);
        if (inLinks.empty()) return std::nullopt;
        const media_v2_pad* receiverSource = t.pad(inLinks[0]->source_id);
        if (receiverSource == nullptr) return std::nullopt;

        V4l2MediaPipeline p;
        p.mMediaPath = mediaPath;
        p.mVideoEntity = videoEntity;
        p.mVideoSinkPad = videoSinks[0]->index;
        p.mReceiverEntity = receiverSource->entity_id;
        p.mReceiverSourcePad = receiverSource->index;

        // The receiver maps its sink pads 1:1 to its source pads (rp1-cfe: sink i -> source
        // i + 4). Only that sink pad may feed this video node, otherwise every channel node of
        // the receiver would show up as the same camera.
        auto receiverSinks = t.padsOf(p.mReceiverEntity, MEDIA_PAD_FL_SINK);
        auto receiverSources = t.padsOf(p.mReceiverEntity, MEDIA_PAD_FL_SOURCE);
        const media_v2_pad* receiverSink = nullptr;
        if (receiverSinks.size() == receiverSources.size()) {
            for (size_t i = 0; i < receiverSources.size(); ++i) {
                if (receiverSources[i]->index == p.mReceiverSourcePad) {
                    receiverSink = receiverSinks[i];
                }
            }
        } else if (!receiverSinks.empty()) {
            receiverSink = receiverSinks[0];
        }
        if (receiverSink == nullptr || t.enabledLinkTo(receiverSink->id) == nullptr) {
            return std::nullopt;
        }

        // Walk upstream until an entity without enabled input: the sensor.
        std::vector<Element> chain;
        chain.push_back({p.mReceiverEntity, "", subdevPathOf(t, p.mReceiverEntity),
                         static_cast<int32_t>(receiverSink->index),
                         static_cast<int32_t>(p.mReceiverSourcePad)});
        const media_v2_pad* sink = receiverSink;
        while (sink != nullptr) {
            if (chain.size() > kMaxChainLength) return std::nullopt;
            const media_v2_link* link = t.enabledLinkTo(sink->id);
            const media_v2_pad* source = link ? t.pad(link->source_id) : nullptr;
            if (source == nullptr) break;

            const media_v2_pad* upstreamSink = nullptr;
            for (const auto* s : t.padsOf(source->entity_id, MEDIA_PAD_FL_SINK)) {
                if (t.enabledLinkTo(s->id) != nullptr) {
                    upstreamSink = s;
                    break;
                }
            }
            const media_v2_entity* e = t.entity(source->entity_id);
            chain.insert(chain.begin(),
                         {source->entity_id, e ? e->name : "", subdevPathOf(t, source->entity_id),
                          upstreamSink ? static_cast<int32_t>(upstreamSink->index) : -1,
                          static_cast<int32_t>(source->index)});
            sink = upstreamSink;
        }
        if (chain.size() < 2) return std::nullopt;

        const Element& sensor = chain.front();
        if (sensor.subdevPath.empty() || !sensorOffersCode(sensor.subdevPath, sensor.sourcePad)) {
            ALOGV("%s: %s: sensor '%s' has no UYVY8_1X16 output", __FUNCTION__, mediaPath.c_str(),
                  sensor.name.c_str());
            return std::nullopt;
        }
        p.mChain = std::move(chain);
        p.mSensorName = p.mChain.front().name;
        ALOGI("%s: YUV pipeline on %s, sensor '%s', %zu elements", __FUNCTION__, mediaPath.c_str(),
              p.mSensorName.c_str(), p.mChain.size());
        return p;
    }
    return std::nullopt;
}

std::vector<V4l2MediaPipeline::Size> V4l2MediaPipeline::frameSizes() const {
    std::vector<Size> sizes;
    const Element& sensor = mChain.front();
    unique_fd fd(::open(sensor.subdevPath.c_str(), O_RDWR));
    if (fd.get() < 0) return sizes;

    for (uint32_t index = 0; index < 64; ++index) {
        v4l2_subdev_frame_size_enum fse{};
        fse.index = index;
        fse.pad = sensor.sourcePad;
        fse.code = kMbusCode;
        fse.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        if (TEMP_FAILURE_RETRY(ioctl(fd.get(), VIDIOC_SUBDEV_ENUM_FRAME_SIZE, &fse)) < 0) break;
        sizes.push_back({fse.max_width, fse.max_height});
        if (fse.min_width != fse.max_width || fse.min_height != fse.max_height) {
            sizes.push_back({fse.min_width, fse.min_height});
        }
    }
    if (sizes.empty()) {
        // No enumeration: use the current format of the sensor.
        v4l2_subdev_format fmt{};
        fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        fmt.pad = sensor.sourcePad;
        if (TEMP_FAILURE_RETRY(ioctl(fd.get(), VIDIOC_SUBDEV_G_FMT, &fmt)) == 0 &&
            fmt.format.width > 0 && fmt.format.height > 0) {
            sizes.push_back({fmt.format.width, fmt.format.height});
        }
    }
    std::sort(sizes.begin(), sizes.end(), [](const Size& a, const Size& b) {
        return a.width * a.height > b.width * b.height;
    });
    sizes.erase(std::unique(sizes.begin(), sizes.end(),
                            [](const Size& a, const Size& b) {
                                return a.width == b.width && a.height == b.height;
                            }),
                sizes.end());
    return sizes;
}

double V4l2MediaPipeline::frameRate(const Size& size) const {
    const Element& sensor = mChain.front();
    unique_fd fd(::open(sensor.subdevPath.c_str(), O_RDWR));
    if (fd.get() < 0) return 0.0;

    double best = 0.0;
    for (uint32_t index = 0; index < 32; ++index) {
        v4l2_subdev_frame_interval_enum fie{};
        fie.index = index;
        fie.pad = sensor.sourcePad;
        fie.code = kMbusCode;
        fie.width = size.width;
        fie.height = size.height;
        fie.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        if (TEMP_FAILURE_RETRY(ioctl(fd.get(), VIDIOC_SUBDEV_ENUM_FRAME_INTERVAL, &fie)) < 0) {
            break;
        }
        if (fie.interval.numerator != 0) {
            best = std::max(best, static_cast<double>(fie.interval.denominator) /
                                          fie.interval.numerator);
        }
    }
    if (best > 0.0) return best;

    // Zero initialized "which" is forced to ACTIVE by the kernel for clients that did not opt in.
    v4l2_subdev_frame_interval fi{};
    fi.pad = sensor.sourcePad;
    if (TEMP_FAILURE_RETRY(ioctl(fd.get(), VIDIOC_SUBDEV_G_FRAME_INTERVAL, &fi)) == 0 &&
        fi.interval.numerator != 0) {
        return static_cast<double>(fi.interval.denominator) / fi.interval.numerator;
    }
    return 0.0;
}

bool V4l2MediaPipeline::configure(const Size& size) const {
    unique_fd mediaFd(::open(mMediaPath.c_str(), O_RDWR));
    if (mediaFd.get() < 0) {
        ALOGE("%s: cannot open %s: %s", __FUNCTION__, mMediaPath.c_str(), strerror(errno));
        return false;
    }
    Topology t;
    if (!loadTopology(mediaFd.get(), &t)) {
        ALOGE("%s: cannot read the media graph of %s", __FUNCTION__, mMediaPath.c_str());
        return false;
    }
    const media_v2_pad* receiverSource = t.pad(mReceiverEntity, mReceiverSourcePad);
    const media_v2_pad* videoSink = t.pad(mVideoEntity, mVideoSinkPad);
    if (receiverSource == nullptr || videoSink == nullptr) {
        ALOGE("%s: media graph of %s changed", __FUNCTION__, mMediaPath.c_str());
        return false;
    }

    // Other consumers of the receiver channel (rp1-cfe: the PiSP front end) only handle Bayer.
    for (const auto& l : t.links) {
        if ((l.flags & MEDIA_LNK_FL_LINK_TYPE) != MEDIA_LNK_FL_DATA_LINK ||
            l.source_id != receiverSource->id || l.sink_id == videoSink->id ||
            !(l.flags & MEDIA_LNK_FL_ENABLED) || (l.flags & MEDIA_LNK_FL_IMMUTABLE)) {
            continue;
        }
        const media_v2_pad* other = t.pad(l.sink_id);
        if (other == nullptr) continue;
        media_link_desc desc{};
        desc.source.entity = mReceiverEntity;
        desc.source.index = mReceiverSourcePad;
        desc.sink.entity = other->entity_id;
        desc.sink.index = other->index;
        desc.flags = 0;
        if (TEMP_FAILURE_RETRY(ioctl(mediaFd.get(), MEDIA_IOC_SETUP_LINK, &desc)) < 0) {
            ALOGW("%s: cannot disable link to entity %u: %s", __FUNCTION__, other->entity_id,
                  strerror(errno));
        }
    }

    media_link_desc desc{};
    desc.source.entity = mReceiverEntity;
    desc.source.index = mReceiverSourcePad;
    desc.sink.entity = mVideoEntity;
    desc.sink.index = mVideoSinkPad;
    desc.flags = MEDIA_LNK_FL_ENABLED;
    if (TEMP_FAILURE_RETRY(ioctl(mediaFd.get(), MEDIA_IOC_SETUP_LINK, &desc)) < 0) {
        ALOGE("%s: cannot enable receiver -> video link: %s", __FUNCTION__, strerror(errno));
        return false;
    }

    // Sensor first, then every downstream sink pad. Source pads of serializer, deserializer and
    // receiver normally follow their sink pad; set them explicitly only if they do not.
    for (const auto& e : mChain) {
        if (e.subdevPath.empty()) {
            ALOGW("%s: entity %u has no subdevice node, format not set", __FUNCTION__, e.entityId);
            continue;
        }
        unique_fd fd(::open(e.subdevPath.c_str(), O_RDWR));
        if (fd.get() < 0) {
            ALOGE("%s: cannot open %s: %s", __FUNCTION__, e.subdevPath.c_str(), strerror(errno));
            return false;
        }
        if (e.sinkPad >= 0 && !setPadFormat(fd.get(), e.sinkPad, size)) {
            ALOGE("%s: %s pad %d: cannot set %ux%u UYVY8_1X16", __FUNCTION__,
                  e.subdevPath.c_str(), e.sinkPad, size.width, size.height);
            return false;
        }
        if (!padFormatMatches(fd.get(), e.sourcePad, size) &&
            !setPadFormat(fd.get(), e.sourcePad, size)) {
            ALOGE("%s: %s pad %d: cannot set %ux%u UYVY8_1X16", __FUNCTION__,
                  e.subdevPath.c_str(), e.sourcePad, size.width, size.height);
            return false;
        }
    }
    ALOGI("%s: %s configured for %ux%u UYVY", __FUNCTION__, mSensorName.c_str(), size.width,
          size.height);
    return true;
}

}  // namespace implementation
}  // namespace device
}  // namespace camera
}  // namespace hardware
}  // namespace android
