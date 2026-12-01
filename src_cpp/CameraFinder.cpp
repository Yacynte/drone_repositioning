#include "CameraFinder.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

#include <unistd.h>

#include <opencv2/videoio.hpp>

namespace fs = std::filesystem;

namespace {

bool isNumber(const std::string& s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c); });
}

// The /dev/v4l/by-id link pointing at device, or device itself if there is none.
std::string stableName(const std::string& device) {
    std::error_code ec;
    const fs::path target = fs::canonical(device, ec);
    if (ec) return device;
    if (device.rfind("/dev/v4l/by-id/", 0) == 0) return device;
    for (const auto& entry : fs::directory_iterator("/dev/v4l/by-id", ec)) {
        std::error_code ec2;
        if (fs::canonical(entry.path(), ec2) == target && !ec2) return entry.path().string();
    }
    return device;
}

void addUnique(std::vector<std::string>& list, const std::string& device) {
    std::error_code ec;
    const fs::path canon = fs::canonical(device, ec);
    for (const auto& existing : list) {
        std::error_code ec2;
        if (existing == device || (!ec && fs::canonical(existing, ec2) == canon && !ec2)) return;
    }
    list.push_back(device);
}

}  // namespace

std::vector<std::string> cameraCandidates(const std::string& request) {
    std::vector<std::string> list;
    if (isNumber(request)) {
        list.push_back("/dev/video" + request);
        return list;
    }
    if (request != "auto") {
        list.push_back(request);
        return list;
    }
    // Only video0 and video1: the drone can carry other cameras (video2, ...) that must
    // never be picked by accident. The repositioning camera is one of these two,
    // depending on enumeration order at boot.
    std::error_code ec;
    for (const char* device : {"/dev/video0", "/dev/video1"}) {
        if (fs::exists(device, ec)) addUnique(list, device);
    }
    return list;
}

CaptureSettings& captureSettings() {
    static CaptureSettings settings;
    return settings;
}

void applyCaptureSettings(cv::VideoCapture& cap, int width, int height, const CaptureSettings& s) {
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
    if (s.fps > 0) cap.set(cv::CAP_PROP_FPS, s.fps);
    if (s.bufferSize > 0) cap.set(cv::CAP_PROP_BUFFERSIZE, s.bufferSize);
}

bool diagnoseCamera(const std::string& request, int width, int height,
                    const std::function<void(const std::string&)>& log) {
    const auto candidates = cameraCandidates(request == "auto" ? "0" : request);
    const std::string device = candidates.empty() ? "/dev/video0" : candidates.front();
    struct Variant { const char* name; CaptureSettings s; };
    const Variant variants[] = {
        {"MJPG + size only (default)", {0, 0}},
        {"+ fps 30", {30, 0}},
        {"+ buffers 1", {0, 1}},
        {"+ buffers 4", {0, 4}},
        {"+ fps 30 + buffers 4 (old settings)", {30, 4}},
    };
    log("[CameraTest] " + device + ", " + std::to_string(width) + "x" + std::to_string(height) +
        ", OpenCV " + CV_VERSION);
    bool any = false;
    for (const auto& v : variants) {
        cv::VideoCapture cap;
        std::ostringstream ss;
        ss << "[CameraTest] " << v.name << ": ";
        if (!cap.open(device, cv::CAP_V4L2)) {
            log(ss.str() + "can't open");
            continue;
        }
        applyCaptureSettings(cap, width, height, v.s);
        const auto t0 = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        cv::Mat frame;
        int good = 0;
        double firstMs = -1;
        while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(6) && good < 10) {
            bool ok = false;
            try { ok = cap.read(frame) && !frame.empty(); } catch (const cv::Exception&) {}
            if (ok) {
                if (good++ == 0)
                    firstMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        if (good > 0) {
            ss << "OK, first frame after " << static_cast<int>(firstMs) << " ms, " << frame.cols << "x"
               << frame.rows << ", " << good << " frames read";
            any = true;
        } else {
            ss << "no frames in 6 s";
        }
        log(ss.str());
        cap.release();
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));  // let the driver settle
    }
    return any;
}

std::vector<std::string> processesUsing(const std::string& device) {
    std::vector<std::string> users;
    std::error_code ec;
    const fs::path target = fs::canonical(device, ec);
    if (ec) return users;
    const std::string self = std::to_string(::getpid());
    for (const auto& proc : fs::directory_iterator("/proc", ec)) {
        const std::string pid = proc.path().filename().string();
        if (!isNumber(pid) || pid == self) continue;
        std::error_code ec2;
        for (const auto& fd : fs::directory_iterator(proc.path() / "fd", ec2)) {  // other users' processes: no access, skipped
            std::error_code ec3;
            if (fs::read_symlink(fd.path(), ec3) == target && !ec3) {
                std::string comm;
                std::ifstream(proc.path() / "comm") >> comm;
                users.push_back(pid + " (" + comm + ")");
                break;
            }
        }
    }
    return users;
}

CameraProbe probeCamera(const std::string& device, int width, int height, cv::VideoCapture& cap, int timeoutMs) {
    CameraProbe p;
    p.device = device;
    p.stable = stableName(device);
    try {
        cap.release();
        if (!cap.open(device, cv::CAP_V4L2)) return p;
        p.opened = true;
        // Same settings openCapture() uses, so the open device can be handed over as is
        applyCaptureSettings(cap, width, height);
        // The UltraSemi camera is slow to start: it gives no frames for about a second after
        // the format is set (the working Python capture script sleeps 1.0 s before reading).
        // Wait the same, then keep trying until the timeout.
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        cv::Mat frame;
        while (!p.gotFrame && std::chrono::steady_clock::now() < deadline) {
            if (cap.read(frame) && !frame.empty()) {
                p.gotFrame = true;
                p.width = frame.cols;
                p.height = frame.rows;
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
    } catch (const cv::Exception&) {
        // treated as "no frame"
    }
    if (!p.ok(width, height)) cap.release();
    return p;
}

std::string findCamera(const std::string& request, int width, int height,
                       const std::function<void(const std::string&)>& log, cv::VideoCapture* keepOpen) {
    const auto candidates = cameraCandidates(request);
    if (candidates.empty() && log) log("[Camera] no video devices found under /dev");
    cv::VideoCapture local;
    cv::VideoCapture& cap = keepOpen ? *keepOpen : local;
    for (const auto& device : candidates) {
        const CameraProbe p = probeCamera(device, width, height, cap);
        if (log) {
            std::ostringstream ss;
            ss << "[Camera] " << device;
            if (p.stable != device) ss << " (" << p.stable << ")";
            if (!p.opened) {
                ss << ": can't open";
            } else if (!p.gotFrame) {
                ss << ": opens but gives no frames";
                const auto users = processesUsing(device);
                if (!users.empty()) {
                    ss << " - in use by process";
                    for (const auto& u : users) ss << " " << u;
                    ss << " (stop it, or run: fuser -k " << device << ")";
                } else {
                    ss << " - no other process of this user holds it (check: sudo fuser -v " << device
                       << "; else replug the camera)";
                }
            } else if (!p.ok(width, height)) {
                ss << ": wrong size " << p.width << "x" << p.height << ", needs " << width << "x" << height
                   << " (--imgWidth/--imgHeight)";
            } else {
                ss << ": OK " << p.width << "x" << p.height;
            }
            log(ss.str());
        }
        if (p.ok(width, height)) {
            if (!keepOpen) cap.release();
            return p.stable;
        }
    }
    return "";
}
