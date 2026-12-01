#include "CameraFinder.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <sstream>
#include <thread>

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
    std::error_code ec;
    if (fs::exists(kPreferredCamera, ec)) list.push_back(kPreferredCamera);

    // USB cameras by name; index0 is the image node, index1 usually metadata
    std::vector<std::string> byId;
    for (const auto& entry : fs::directory_iterator("/dev/v4l/by-id", ec)) {
        const std::string name = entry.path().string();
        if (name.find("video-index0") != std::string::npos) byId.push_back(name);
    }
    std::sort(byId.begin(), byId.end());
    for (const auto& d : byId) addUnique(list, d);

    // Plain /dev/videoN, lowest number first (0 before 1)
    std::vector<std::pair<int, std::string>> numbered;
    for (const auto& entry : fs::directory_iterator("/dev", ec)) {
        const std::string name = entry.path().filename().string();
        if (name.rfind("video", 0) == 0 && isNumber(name.substr(5)))
            numbered.emplace_back(std::stoi(name.substr(5)), entry.path().string());
    }
    std::sort(numbered.begin(), numbered.end());
    for (const auto& [n, d] : numbered) addUnique(list, d);
    return list;
}

CameraProbe probeCamera(const std::string& device, int width, int height, int tries) {
    CameraProbe p;
    p.device = device;
    p.stable = stableName(device);
    cv::VideoCapture cap;
    try {
        if (!cap.open(device, cv::CAP_V4L2)) return p;
        p.opened = true;
        cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        cv::Mat frame;
        for (int i = 0; i < tries && !p.gotFrame; ++i) {
            if (cap.read(frame) && !frame.empty()) {
                p.gotFrame = true;
                p.width = frame.cols;
                p.height = frame.rows;
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        }
    } catch (const cv::Exception&) {
        // treated as "no frame"
    }
    cap.release();
    return p;
}

std::string findCamera(const std::string& request, int width, int height,
                       const std::function<void(const std::string&)>& log) {
    const auto candidates = cameraCandidates(request);
    if (candidates.empty() && log) log("[Camera] no video devices found under /dev");
    for (const auto& device : candidates) {
        const CameraProbe p = probeCamera(device, width, height);
        if (log) {
            std::ostringstream ss;
            ss << "[Camera] " << device;
            if (p.stable != device) ss << " (" << p.stable << ")";
            if (!p.opened) ss << ": can't open";
            else if (!p.gotFrame) ss << ": opens but gives no frames";
            else ss << ": OK " << p.width << "x" << p.height;
            log(ss.str());
        }
        if (p.gotFrame) return p.stable;
    }
    return "";
}
