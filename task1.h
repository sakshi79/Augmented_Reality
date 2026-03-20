#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

// ── Task 1: Detect and Extract Target Corners ─────────────────────────────────

/**
 * Detect checkerboard corners in a grayscale frame.
 * Runs findChessboardCorners() with adaptive thresh + normalize + fast-check,
 * then refines to sub-pixel accuracy with cornerSubPix().
 *
 * @param gray       Grayscale input frame
 * @param corners    Output: detected corner positions (sub-pixel refined)
 * @return           true if all BOARD_COLS×BOARD_ROWS corners were found
 */
bool detectCorners(const cv::Mat& gray,
                   std::vector<cv::Point2f>& corners);

/**
 * Draw corners and a status bar on a colour frame.
 * Shows corner markers, count, and first-corner coordinates as overlays.
 *
 * @param frame      BGR frame to annotate (modified in place)
 * @param corners    Corner positions returned by detectCorners()
 * @param found      Whether corners were successfully detected
 */
void drawCornersOverlay(cv::Mat& frame,
                        const std::vector<cv::Point2f>& corners,
                        bool found);

/**
 * Run the Task 1 interactive loop.
 * Opens a webcam / video source, detects corners each frame,
 * and displays the annotated feed.
 *
 * @param argc  forwarded from main
 * @param argv  forwarded from main (argv[2] = optional camera index / file)
 */
void runTask1(int argc, char* argv[]);
