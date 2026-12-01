#pragma once
// Finds a working V4L2 camera for --mode live.
//
// request:
//   "auto"            try the preferred camera, then every /dev/v4l/by-id/*video-index0,
//                     then /dev/video0, /dev/video1, ... and return the first that delivers a frame
//   "0", "1", ...     /dev/video<N>
//   "/dev/..."        that device path
// A device only counts if it opens with V4L2 and returns a non-empty frame: on Jetson
// one USB camera usually creates two nodes (video0 = images, video1 = metadata) and
// only one of them gives frames.
//
// The result is the stable /dev/v4l/by-id/... link of the device when one exists, so a
// reconnect after the camera is replugged finds it again even if its /dev/videoN number
// changed. Returns "" if no camera works.
#include <functional>
#include <string>
#include <vector>

// The camera the system was built around; tried first in "auto" mode.
inline const std::string kPreferredCamera = "/dev/v4l/by-id/usb-UltraSemi_USB3_Video_20210623-video-index0";

struct CameraProbe {
    std::string device;   // path that was tried
    std::string stable;   // by-id link for it, or device if there is none
    bool opened = false;
    bool gotFrame = false;
    int width = 0, height = 0;
};

// Candidate device paths for request (no probing).
std::vector<std::string> cameraCandidates(const std::string& request);

// Opens device with V4L2 (MJPG, width x height), reads up to `tries` frames.
CameraProbe probeCamera(const std::string& device, int width, int height, int tries = 15);

// Returns the first working camera for request, or "" if none. log gets one line per
// candidate tried (may be empty).
std::string findCamera(const std::string& request, int width, int height,
                       const std::function<void(const std::string&)>& log = {});
