#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

// ── Task 5: Project Outside Corners ──────────────────────────────────────────
//
// Uses projectPoints() to reproject the four extreme internal corners of the
// board back onto the image plane in real time and verifies they land on the
// correct physical locations.  This is a direct visual check that the camera
// calibration and pose estimation (solvePnP) are working correctly.
//
// The four corners (TL, TR, BL, BR) are projected from exact world coordinates
// and should sit precisely on the physical corner intersections of the board.
// A connecting outline rectangle is also drawn between them.

/**
 * Reproject and draw the four outside corners of the checkerboard.
 *
 * The four world points are the extreme internal corners:
 *   TL = (0,           0,           0)
 *   TR = (BOARD_COLS-1, 0,           0)
 *   BL = (0,           -(BOARD_ROWS-1), 0)
 *   BR = (BOARD_COLS-1, -(BOARD_ROWS-1), 0)
 *
 * Each is projected with projectPoints() and drawn as a filled circle.
 * The outline rectangle is drawn connecting them in order.
 * Coordinate labels (TL / TR / BL / BR) are placed beside each point.
 *
 * @param frame         BGR frame to annotate (modified in place)
 * @param cameraMatrix  3×3 intrinsic matrix K from calibration
 * @param distCoeffs    Distortion coefficients from calibration
 * @param rvec          Rotation vector from estimatePose()
 * @param tvec          Translation vector from estimatePose()
 */
void projectOutsideCorners(cv::Mat& frame,
                            const cv::Mat& cameraMatrix,
                            const cv::Mat& distCoeffs,
                            const cv::Mat& rvec,
                            const cv::Mat& tvec);

/**
 * Run the Task 5 interactive loop.
 *
 * Loads calibration.yml, opens the webcam, and each frame:
 *   - detects the checkerboard
 *   - runs solvePnP() for pose
 *   - calls projectOutsideCorners() to draw TL/TR/BL/BR on the image
 *
 * Press 's' to save a snapshot, 'q'/ESC to quit.
 */
void runTask5(int argc, char* argv[]);