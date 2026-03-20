#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

// ── Checkerboard configuration ────────────────────────────────────────────────
constexpr int   BOARD_COLS = 9;                      // internal corners, horizontal
constexpr int   BOARD_ROWS = 6;                      // internal corners, vertical
const cv::Size  BOARD_SIZE(BOARD_COLS, BOARD_ROWS);  // (9, 6)

// Square side length in real-world units (treat each square as 1 unit)
constexpr float SQUARE_SIZE = 1.0f;

// ── Sub-pixel refinement ──────────────────────────────────────────────────────
const cv::Size      SUBPIX_WIN(11, 11);
const cv::Size      SUBPIX_ZERO(-1, -1);
const cv::TermCriteria SUBPIX_CRITERIA(
    cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001);

// ── Shared helpers ────────────────────────────────────────────────────────────

/**
 * Open a video source from the command line.
 * argv[2] (if present) is interpreted as:
 *   - a numeric string  → webcam index
 *   - a filename        → video file or image (treated as 1-frame video)
 * Falls back to webcam 0 if not provided.
 */
inline cv::VideoCapture openVideoSource(int argc, char* argv[])
{
    cv::VideoCapture cap;
    if (argc > 2) {
        std::string arg(argv[2]);
        bool isNum = !arg.empty() &&
                     std::all_of(arg.begin(), arg.end(), ::isdigit);
        if (isNum)
            cap.open(std::stoi(arg));   // webcam index
        else
            cap.open(arg);              // video file / image sequence
    } else {
        cap.open(0);                    // default webcam
    }
    return cap;
}

/**
 * Returns true if argv[2] looks like an image file path
 * (.png / .jpg / .jpeg / .bmp / .tif / .tiff / .webp).
 */
inline bool argIsImageFile(int argc, char* argv[])
{
    if (argc <= 2) return false;
    std::string a(argv[2]);
    // lowercase extension check
    auto ext = a.substr(a.find_last_of('.') + 1);
    for (auto& c : ext) c = static_cast<char>(std::tolower(c));
    return ext=="png"||ext=="jpg"||ext=="jpeg"||
           ext=="bmp"||ext=="tif"||ext=="tiff"||ext=="webp";
}

/**
 * Returns true if argv[2] looks like a video file path
 * (.mp4 / .avi / .mov / .mkv / .wmv).
 */
inline bool argIsVideoFile(int argc, char* argv[])
{
    if (argc <= 2) return false;
    std::string a(argv[2]);
    auto ext = a.substr(a.find_last_of('.') + 1);
    for (auto& c : ext) c = static_cast<char>(std::tolower(c));
    return ext=="mp4"||ext=="avi"||ext=="mov"||ext=="mkv"||ext=="wmv";
}

// Draw a dark status bar at the bottom of a frame.
inline void drawStatusBar(cv::Mat& frame,
                          const std::string& label,
                          bool ok)
{
    cv::rectangle(frame,
                  cv::Point(0, frame.rows - 40),
                  cv::Point(frame.cols, frame.rows),
                  cv::Scalar(30, 30, 30), cv::FILLED);
    cv::putText(frame, label,
                cv::Point(10, frame.rows - 12),
                cv::FONT_HERSHEY_SIMPLEX, 0.65,
                ok ? cv::Scalar(0, 200, 0) : cv::Scalar(0, 100, 255), 2);
}