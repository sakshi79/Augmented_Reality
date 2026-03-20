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
//   1  Cube          2  Sphere
//   3  Icosahedron   4  Octahedron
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
enum class Shape { CUBE = 0, SPHERE, ICOSAHEDRON, OCTAHEDRON };

// ── Wireframe geometry builders ───────────────────────────────────────────────
std::vector<Line3D> buildCube       (float cx, float cy, float size   = 2.5f);
std::vector<Line3D> buildSphere     (float cx, float cy, float radius = 1.5f,
                                     int stacks = 6, int slices = 10);
std::vector<Line3D> buildIcosahedron(float cx, float cy, float radius = 1.8f);
std::vector<Line3D> buildOctahedron (float cx, float cy, float radius = 1.8f);

// ── Wireframe renderer ────────────────────────────────────────────────────────
void drawVirtualObject(cv::Mat& frame,
                       const std::vector<Line3D>& lines,
                       const cv::Mat& cameraMatrix,
                       const cv::Mat& distCoeffs,
                       const cv::Mat& rvec,
                       const cv::Mat& tvec);

// ── Entry point ───────────────────────────────────────────────────────────────
void runTask6(int argc, char* argv[]);