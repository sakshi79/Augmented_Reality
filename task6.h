#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

// ── Task 6: Virtual 3-D Shapes  (wireframe + shaded, combined) ───────────────
//
// Renders one of four selectable shapes floating above the checkerboard.
// Two render modes are available, toggled live with Tab or the on-screen button:
//
//   Wireframe  — pure OpenCV: projectPoints() + cv::line(), no extra deps
//   Shaded     — OpenGL fixed-function Phong shading via GLFW offscreen render,
//                composited back onto the webcam frame with glReadPixels
//
// Shapes (press 1–4 or click):
//   1  Eiffel Tower   2  DNA Helix
//   3  Icosahedron    4  UFO
//
// Controls:
//   1–4      select shape
//   Tab      toggle wireframe / shaded
//   s        save snapshot
//   q / ESC  quit

// ── Shared line-segment type (wireframe path) ─────────────────────────────────
struct Line3D {
    cv::Point3f a, b;
    cv::Scalar  color;
    int         thick;
};

// ── Shape selector ────────────────────────────────────────────────────────────
//  Enum values intentionally kept at 0–3 so existing key/button index logic
//  (key - '1', static_cast<int>(shape)) works without modification.
enum class Shape { CUBE = 0, SPHERE, ICOSAHEDRON, OCTAHEDRON };
//                 ^^^^ maps to Eiffel Tower        ^^^^^^^^ maps to UFO

// ── Wireframe geometry builders ───────────────────────────────────────────────
// Eiffel Tower — leaning lattice frame with tiered cross-bracing
std::vector<Line3D> buildEiffelTower(float cx, float cy, float scale = 1.0f);

// DNA Double Helix — two counter-phase helices connected by rungs
std::vector<Line3D> buildDNA        (float cx, float cy);

// Icosahedron — 30 edges coloured by height zone (6-band gradient)
std::vector<Line3D> buildIcosahedron(float cx, float cy, float radius = 1.8f);

// UFO — lens hull + rim glow rings + landing legs + tractor beam
std::vector<Line3D> buildUFO        (float cx, float cy, float scale = 1.0f);

// ── Wireframe renderer ────────────────────────────────────────────────────────
void drawVirtualObject(cv::Mat& frame,
                       const std::vector<Line3D>& lines,
                       const cv::Mat& cameraMatrix,
                       const cv::Mat& distCoeffs,
                       const cv::Mat& rvec,
                       const cv::Mat& tvec);

// ── Entry point ───────────────────────────────────────────────────────────────
void runTask6(int argc, char* argv[]);