#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

// ── Task 7: Detect Robust Features ───────────────────────────────────────────
//
// Implements Harris corner detection on a live video stream.
//
// Harris corners are detected by analysing the local auto-correlation matrix
// (second-moment matrix M) of image gradients.  For each pixel:
//
//   R = det(M) - k * trace(M)^2
//
//   R >> 0  → corner  (eigenvalues both large)
//   R << 0  → edge    (one eigenvalue large)
//   R ≈ 0   → flat    (both eigenvalues small)
//
// Three parameters are controlled via clickable ▲ / ▼ buttons drawn directly
// on the video frame.  Clicking ▲ increments, ▼ decrements each parameter:
//
//   Block size   (2–15)  — neighbourhood size for the gradient matrix M
//   Aperture     (3/5/7) — Sobel kernel size used to compute image gradients
//   Threshold %  (0–100) — fraction of peak response required to count as corner
//
// Two windows are shown:
//   "Task 7 – Live Features"  — frame with corner dots and the control panel
//   "Task 7 – Response Map"   — Harris R map false-coloured as a heat-map
//
// Press 's' to save both windows as snapshots.
// Press 'q' or ESC to quit.

/**
 * Detect Harris corners in a grayscale image.
 *
 * @param gray         Single-channel input image
 * @param blockSize    Neighbourhood window for M (typical: 2–5)
 * @param apertureSize Sobel kernel size: must be 3, 5, or 7
 * @param kHarris      Harris free parameter k (typical: 0.04–0.06)
 * @param threshold    Fraction of max response to keep as corners (0.0–1.0)
 * @return             Vector of detected corner pixel positions
 */
std::vector<cv::Point> detectHarrisCorners(const cv::Mat& gray,
                                            int    blockSize    = 2,
                                            int    apertureSize = 3,
                                            double kHarris      = 0.04,
                                            double threshold    = 0.05);

/**
 * Render Harris corners onto a colour frame and produce a heat-map response image.
 *
 * @param frame       BGR frame to draw corners on (modified in place)
 * @param corners     Detected corners from detectHarrisCorners()
 * @param response    Raw Harris response map (float, single-channel)
 * @param responseVis Output: false-colour heat-map of the response (BGR)
 */
void drawHarrisResults(cv::Mat& frame,
                       const std::vector<cv::Point>& corners,
                       const cv::Mat& response,
                       cv::Mat& responseVis);

/**
 * Run the Task 7 interactive loop.
 *
 * Opens two windows.  Three ▲/▼ button pairs are drawn on the live frame;
 * clicking them adjusts blockSize, aperture, and threshold in real time.
 * Prints feature count and current parameters to the terminal every 30 frames.
 *
 * Press 's' to save snapshots, 'q'/ESC to quit.
 */
void runTask7(int argc, char* argv[]);