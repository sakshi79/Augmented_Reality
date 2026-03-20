#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

// ── Task 8: Custom Target AR (ORB feature matching) ───────────────────────────
//
// Tracks any flat, texture-rich target using ORB features + homography,
// then overlays virtual 3-D objects anchored to the target.
//
// Pipeline per frame:
//   ORB(reference) ── kNN match (Lowe ratio 0.75) ──► good matches
//   ORB(frame)                                         ↓
//                                          findHomography (RANSAC)
//                                                       ↓
//                        refCorners [TL,TR,BR,BL] ──► trackedCorners
//                                                       ↓
//              worldPts (flat plane, physW x physH) ──► solvePnP
//                                                       ↓
//                             drawAxes + drawVirtualObject (pyramid + cube)
//
// Good targets: book covers, posters, magazines, printed photos, box faces.
// Poor targets: plain coloured walls, reflective or transparent surfaces,
//               objects with no texture or contrast.

// ── CustomTarget ─────────────────────────────────────────────────────────────

struct CustomTarget {
    cv::Mat                   refImage;   ///< BGR reference image
    std::vector<cv::KeyPoint> refKps;     ///< ORB keypoints in reference
    cv::Mat                   refDesc;    ///< ORB descriptors in reference
    cv::Ptr<cv::ORB>          orb;        ///< shared ORB detector (same params for frame)
    float                     physW = 1.0f;
    float                     physH = 1.0f;
    std::string               name;
};

// ── Functions ─────────────────────────────────────────────────────────────────

/**
 * Load reference image, apply CLAHE, compute ORB features.
 * physH = -1 means auto-compute from image aspect ratio (done in runTask8).
 */
CustomTarget loadCustomTarget(const std::string& imagePath,
                              float physW = 1.0f,
                              float physH = -1.0f);

/**
 * Detect and track the custom target in one frame.
 *
 * Uses kNN matching + Lowe ratio test + RANSAC homography.
 *
 * @param outMatchCount  Optional: receives the number of RANSAC inliers
 * @return               true if target found and pose estimated
 */
bool detectCustomTarget(const cv::Mat& frame,
                        const cv::Mat& gray,
                        const CustomTarget& target,
                        const cv::Mat& K,
                        const cv::Mat& D,
                        cv::Mat& rvec,
                        cv::Mat& tvec,
                        std::vector<cv::Point2f>& trackedCorners,
                        int* outMatchCount = nullptr);

/**
 * Draw tracked boundary quad, TL/TR/BR/BL labels, and board axes.
 */
void drawTargetOverlay(cv::Mat& frame,
                       const std::vector<cv::Point2f>& corners,
                       const cv::Mat& K,
                       const cv::Mat& D,
                       const cv::Mat& rvec,
                       const cv::Mat& tvec);

/** Run the Task 8 interactive loop. */
void runTask8(int argc, char* argv[]);