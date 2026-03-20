#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

// ── Task 4: Project Virtual Objects onto the Scene ────────────────────────────

/**
 * Project and draw a wireframe cube anchored to the checkerboard.
 * The cube sits on the board with its base corner at (originCol, originRow)
 * and extends sideLen units in X, Y, and -Z (out of the board toward camera).
 *
 * @param frame         BGR frame to draw on (modified in place)
 * @param cameraMatrix  Intrinsic matrix
 * @param distCoeffs    Distortion coefficients
 * @param rvec          Rotation vector from estimatePose()
 * @param tvec          Translation vector from estimatePose()
 * @param originCol     Board-space column offset for cube base (default 0)
 * @param originRow     Board-space row offset for cube base (default 0)
 * @param sideLen       Cube side length in board units (default 2)
 */
void drawVirtualCube(cv::Mat& frame,
                     const cv::Mat& cameraMatrix,
                     const cv::Mat& distCoeffs,
                     const cv::Mat& rvec,
                     const cv::Mat& tvec,
                     float originCol = 0.f,
                     float originRow = 0.f,
                     float sideLen   = 2.f);

/**
 * Run the Task 4 interactive loop.
 * Loads calibration, detects the board, estimates pose, and renders a
 * virtual cube that follows the board as camera or target moves.
 */
void runTask4(int argc, char* argv[]);
