#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

// ── Task 2: Select Calibration Images ────────────────────────────────────────
//
// Responsibility: detect corners live, let the user press 's' to save frames,
// and accumulate the corner_list / point_list ready for Task 3 calibration.
//
// Types used throughout (exactly as specified in the assignment):
//
//   std::vector<cv::Vec3f>                point_set   — 3-D world coords, one frame
//   std::vector<std::vector<cv::Vec3f>>   point_list  — one point_set per saved frame
//   std::vector<std::vector<cv::Point2f>> corner_list — one corner_set per saved frame

/**
 * Build the 3-D world point_set for one checkerboard view.
 *
 * World coordinates are in units of one square side (SQUARE_SIZE).
 * Origin (0,0,0) = upper-left internal corner.
 * +X along columns, -Y along rows (so +Z faces the viewer):
 *   corner (col, row) → Vec3f( col * SQUARE_SIZE, -row * SQUARE_SIZE, 0 )
 *
 * The vector is BOARD_COLS × BOARD_ROWS entries long and is identical for
 * every captured frame — world coords are fixed to the target, not the camera.
 */
std::vector<cv::Vec3f> buildPointSet();

/**
 * Interactive calibration-image selection loop.
 *
 * Opens the webcam (or video source from argv[2]), shows live corner detection,
 * and waits for user input:
 *   's' — save the most recently detected corners + matching point_set.
 *          Uses cached corners so the board does not have to be visible at the
 *          exact moment 's' is pressed.  Also writes calib_N.png to disk.
 *   'q' / ESC — quit (returns with whatever has been saved so far).
 *
 * @param argc / argv   Forwarded for video-source selection
 * @param corner_list   Output: accumulated 2-D corner sets
 * @param point_list    Output: matching 3-D world point sets (one per frame)
 * @param imageSize     Output: frame resolution (passed on to Task 3)
 */
void selectCalibrationImages(int argc, char* argv[],
                              std::vector<std::vector<cv::Point2f>>& corner_list,
                              std::vector<std::vector<cv::Vec3f>>&   point_list,
                              cv::Size& imageSize);

/**
 * Top-level Task 2 runner.
 * Opens the camera, runs selectCalibrationImages(), and reports how many
 * frames were saved.  Does NOT calibrate — that is Task 3.
 */
void runTask2(int argc, char* argv[]);