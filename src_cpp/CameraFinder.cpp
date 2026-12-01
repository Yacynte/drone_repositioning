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
using Clock = std::chrono::steady_clock;

namespace {

bool isNumber(const std::string& s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c); });
}

int msSince(Clock::time_point t) {
    return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t).count());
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

bool safeRead(cv::VideoCapture& cap, cv::Mat& frame, std::string* error) {
    try {
        return cap.read(frame) && !frame.empty();
    } catch (const cv::Exception& e) {
        if (error) *error = e.what();
    } catch (const std::exception& e) {
        if (error) *error = e.what();
    }
    return false;
}

std::string describeCapture(cv::VideoCapture& cap) {
    const int fourcc = static_cast<int>(cap.get(cv::CAP_PROP_FOURCC));
    std::string code;
    for (int i = 0; i < 4; ++i) {
        const char c = static_cast<char>((fourcc >> (8 * i)) & 0xFF);
        code += std::isprint(static_cast<unsigned char>(c)) ? c : '?';
    }
    std::ostringstream ss;
    ss << code << " " << cap.get(cv::CAP_PROP_FRAME_WIDTH) << "x" << cap.get(cv::CAP_PROP_FRAME_HEIGHT)
       << " @" << cap.get(cv::CAP_PROP_FPS) << "fps, buffers " << cap.get(cv::CAP_PROP_BUFFERSIZE)
       << ", backend " << cap.getBackendName();
    return ss.str();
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

CameraProbe probeCamera(const std::string& device, int width, int height, cv::VideoCapture& cap,
                        const LogFn& log, int timeoutMs) {
    auto say = [&](const std::string& line) { if (log) log("[Camera]   " + line); };
    CameraProbe p;
    p.device = device;
    p.stable = stableName(device);
    const auto t0 = Clock::now();
    int reads = 0, failed = 0, exceptions = 0, slowestMs = 0;
    try {
        cap.release();
        if (!cap.open(device, cv::CAP_V4L2)) {
            say(device + ": open() failed after " + std::to_string(msSince(t0)) + " ms");
            return p;
        }
        p.opened = true;
        applyCaptureSettings(cap, width, height);
        say(device + ": opened in " + std::to_string(msSince(t0)) + " ms, camera reports " + describeCapture(cap));

        // The UltraSemi camera is slow to start: it gives no frames for about a second after
        // the format is set (the working Python capture script sleeps 1.0 s before reading).
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
        cv::Mat frame;
        do {  // at least one read, whatever timeoutMs is
            const auto tr = Clock::now();
            // A read that throws must not end the probe: the first frames after the camera
            // starts can be broken, the following ones are fine (seen with --camera-test).
            std::string readError;
            const bool ok = safeRead(cap, frame, &readError);
            const int readMs = msSince(tr);
            slowestMs = std::max(slowestMs, readMs);
            ++reads;
            if (!readError.empty() && exceptions++ == 0) {
                p.error = readError;
                say("read " + std::to_string(reads) + " threw (ignored, retrying): " + readError);
            }
            if (ok) {
                p.gotFrame = true;
                p.width = frame.cols;
                p.height = frame.rows;
                say("frame " + std::to_string(p.width) + "x" + std::to_string(p.height) + " on read " +
                    std::to_string(reads) + ", " + std::to_string(msSince(t0)) + " ms after open");
                break;
            }
            ++failed;
            if (failed == 1 && readError.empty())
                say("first read gave no frame (after " + std::to_string(readMs) + " ms), retrying for " +
                    std::to_string(timeoutMs) + " ms");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        } while (Clock::now() < deadline);
    } catch (const cv::Exception& e) {
        p.error = e.what();
        say("OpenCV exception: " + p.error);
    } catch (const std::exception& e) {
        p.error = e.what();
        say("exception: " + p.error);
    }
    if (p.opened && !p.gotFrame)
        say("no frame: " + std::to_string(reads) + " reads, " + std::to_string(failed) + " failed (" +
            std::to_string(exceptions) + " threw), slowest read " + std::to_string(slowestMs) + " ms, " +
            std::to_string(msSince(t0)) + " ms in total");
    else if (p.gotFrame && exceptions > 0)
        say(std::to_string(exceptions) + " read(s) threw before the first good frame (normal for this camera)");
    if (!p.ok(width, height)) cap.release();
    return p;
}

bool diagnoseCamera(const std::string& request, int width, int height, const LogFn& log) {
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
        try {
            if (!cap.open(device, cv::CAP_V4L2)) {
                log(ss.str() + "can't open");
                continue;
            }
            applyCaptureSettings(cap, width, height, v.s);
            ss << "(" << describeCapture(cap) << ") ";
            const auto t0 = Clock::now();
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            cv::Mat frame;
            int good = 0, firstMs = -1, threw = 0;
            std::string firstError;
            while (msSince(t0) < 6000 && good < 30) {
                std::string err;
                if (safeRead(cap, frame, &err)) {
                    if (good++ == 0) firstMs = msSince(t0);
                } else {
                    if (!err.empty() && threw++ == 0) firstError = err;
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            }
            if (threw > 0) ss << "[" << threw << " read(s) threw: " << firstError << "] ";
            if (good > 0) {
                const double fps = good > 1 ? 1000.0 * (good - 1) / std::max(1, msSince(t0) - firstMs) : 0.0;
                ss << "OK, first frame after " << firstMs << " ms, " << frame.cols << "x" << frame.rows << ", "
                   << good << " frames, ~" << static_cast<int>(fps) << " fps";
                any = true;
            } else {
                ss << "no frames in 6 s";
            }
        } catch (const cv::Exception& e) {
            ss << "OpenCV exception: " << e.what();
        }
        log(ss.str());
        cap.release();
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));  // let the driver settle
    }
    return any;
}

std::string findCamera(const std::string& request, int width, int height, const LogFn& log,
                       cv::VideoCapture* keepOpen) {
    const auto candidates = cameraCandidates(request);
    if (candidates.empty() && log) log("[Camera] no video devices found under /dev");
    cv::VideoCapture local;
    cv::VideoCapture& cap = keepOpen ? *keepOpen : local;
    for (const auto& device : candidates) {
        if (log) log("[Camera] Probing " + device);
        const CameraProbe p = probeCamera(device, width, height, cap, log);
        if (log) {
            std::ostringstream ss;
            ss << "[Camera] " << device;
            if (p.stable != device) ss << " (" << p.stable << ")";
            if (!p.opened) {
                ss << ": can't open";
            } else if (!p.gotFrame) {
                ss << ": opens but gives no frames";
                if (!p.error.empty()) ss << " (OpenCV error, see above)";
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
