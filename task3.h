#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

// ── Task 3: Calibrate Camera & Estimate Pose ──────────────────────────────────
//
// Responsibility:
//   1. Re-open the camera, collect calibration frames (pressing 's'), run
//      cv::calibrateCamera(), and save results to calibration.yml.
//   2. Using the saved calibration, run solvePnP() each frame to estimate the
//      camera pose relative to the board, and draw the world axes on screen.

// ── Calibration ───────────────────────────────────────────────────────────────

/**
 * Collect calibration frames and run cv::calibrateCamera().
 *
 * Opens the camera, detects corners, lets the user press 's' to save frames
 * (minimum 5 required), then 'c' to trigger calibration.
 * Prints the RMS reprojection error, camera matrix, and distortion coefficients.
 * Saves results to outputFile (YAML).
 *
 * @param argc / argv    Forwarded for video-source selection
 * @param cameraMatrix   Output: 3×3 intrinsic matrix K
 * @param distCoeffs     Output: distortion coefficients (k1,k2,p1,p2,k3)
 * @param outputFile     YAML file to write (default "calibration.yml")
 * @return               RMS reprojection error in pixels, or -1 on failure
 */
double calibrateFromImages(int argc, char* argv[],
                            cv::Mat& cameraMatrix,
                            cv::Mat& distCoeffs,
                            const std::string& outputFile = "calibration.yml");

/**
 * Load a previously saved calibration from a YAML file.
 *
 * @param filename      Path written by calibrateFromImages()
 * @param cameraMatrix  Output: intrinsic matrix K
 * @param distCoeffs    Output: distortion coefficients
 * @return              true on success
 */
bool loadCalibration(const std::string& filename,
                     cv::Mat& cameraMatrix,
                     cv::Mat& distCoeffs);

// ── Pose estimation ───────────────────────────────────────────────────────────

/**
 * Estimate the camera pose relative to the checkerboard using solvePnP().
 *
 * @param corners       2-D image corners from Task 1 detectCorners()
 * @param cameraMatrix  Intrinsic matrix K
 * @param distCoeffs    Distortion coefficients
 * @param rvec          Output: rotation vector (Rodrigues)
 * @param tvec          Output: translation vector
 * @return              true on success
 */
bool estimatePose(const std::vector<cv::Point2f>& corners,
                  const cv::Mat& cameraMatrix,
                  const cv::Mat& distCoeffs,
                  cv::Mat& rvec,
                  cv::Mat& tvec);

/**
 * Project the board's world-space axes onto the image and draw them.
 * X = red, Y = green, Z = blue (pointing out of the board toward the camera).
 *
 * @param frame         BGR frame to annotate (modified in place)
 * @param cameraMatrix  Intrinsic matrix K
 * @param distCoeffs    Distortion coefficients
 * @param rvec          Rotation vector from estimatePose()
 * @param tvec          Translation vector from estimatePose()
 * @param axisLength    Length of each arrow in board units (default 3)
 */
void drawAxes(cv::Mat& frame,
              const cv::Mat& cameraMatrix,
              const cv::Mat& distCoeffs,
              const cv::Mat& rvec,
              const cv::Mat& tvec,
              float axisLength = 3.0f);

/**
 * Top-level Task 3 runner.
 * Runs calibrateFromImages() to produce calibration.yml, then enters a live
 * pose-estimation loop drawing the board axes on every detected frame.
 */
void runTask3(int argc, char* argv[]);