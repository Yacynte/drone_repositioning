#pragma once
// Finds a working V4L2 camera for --mode live.
//
// request:
//   "auto"            try /dev/video0, then /dev/video1, and use the first that works.
//                     Never looks further: the drone can carry other cameras (video2, ...).
//   "0", "1", ...     /dev/video<N>
//   "/dev/..."        that device path
// A device only counts if it opens with V4L2 and delivers a frame of the requested size:
// on Jetson one USB camera usually creates two nodes (video0 = images, video1 = metadata),
// a camera held by another process opens but gives no frames, and the frame pipeline
// (shared memory, RtspReader) only accepts the configured size.
//
// The result is the stable /dev/v4l/by-id/... link of the device when one exists, so a
// reconnect after the camera is replugged finds it again even if its /dev/videoN number
// changed. Returns "" if no camera works.
#include <functional>
#include <string>
#include <vector>

#include <opencv2/videoio.hpp>

// The camera the system was built around. Only a fallback default for openCapture(); the
// camera actually used comes from findCamera().
inline const std::string kPreferredCamera = "/dev/v4l/by-id/usb-UltraSemi_USB3_Video_20210623-video-index0";

struct CameraProbe {
    std::string device;   // path that was tried
    std::string stable;   // by-id link for it, or device if there is none
    bool opened = false;
    bool gotFrame = false;
    int width = 0, height = 0;
    bool ok(int w, int h) const { return gotFrame && width == w && height == h; }
};

// Candidate device paths for request (no probing).
std::vector<std::string> cameraCandidates(const std::string& request);

// Opens device into cap with the capture settings ImageMatcher uses (V4L2, MJPG, width x
// height, 30 fps), waits 1 s for the camera to start, then up to timeoutMs more for a first
// frame. cap stays open only if the probe is ok().
CameraProbe probeCamera(const std::string& device, int width, int height, cv::VideoCapture& cap,
                        int timeoutMs = 5000);

// Processes (other than this one) that have device open, as "PID (name)". Only processes of
// the same user are visible without root.
std::vector<std::string> processesUsing(const std::string& device);

// Returns the first working camera for request, or "" if none. log gets one line per
// candidate (may be empty). If keepOpen is given, the working camera is left open in it,
// ready to read, so it doesn't have to be opened a second time.
std::string findCamera(const std::string& request, int width, int height,
                       const std::function<void(const std::string&)>& log = {},
                       cv::VideoCapture* keepOpen = nullptr);
