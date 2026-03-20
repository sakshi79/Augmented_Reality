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

// Open a VideoCapture from argv[2] (numeric index or filename), or default to 0.
inline cv::VideoCapture openVideoSource(int argc, char* argv[])
{
    cv::VideoCapture cap;
    if (argc > 2) {
        std::string arg(argv[2]);
        bool isNum = !arg.empty() &&
                     std::all_of(arg.begin(), arg.end(), ::isdigit);
        cap.open(isNum ? std::stoi(arg) : 0);
        if (!isNum) cap.open(arg);          // re-open as filename if not numeric
        if (isNum)  cap.open(std::stoi(arg));
    } else {
        cap.open(0);
    }
    return cap;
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
