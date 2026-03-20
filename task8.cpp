#include "task8.h"
#include "task3.h"
#include "task6.h"
#include "config.h"

#include <iostream>
#include <iomanip>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ─────────────────────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────────────────────

static std::string stemOf(const std::string& p)
{
    auto sl = p.find_last_of("/\\");
    std::string f = (sl == std::string::npos) ? p : p.substr(sl+1);
    auto dt = f.find_last_of('.');
    return (dt == std::string::npos) ? f : f.substr(0, dt);
}

static std::string fmt3(const cv::Mat& v, int dec=2)
{
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(dec)
       << "(" << v.at<double>(0)
       << ", " << v.at<double>(1)
       << ", " << v.at<double>(2) << ")";
    return ss.str();
}

// Try to open a VideoCapture, trying multiple device indices if needed
static cv::VideoCapture openCameraSafe(int argc, char* argv[])
{
    cv::VideoCapture cap;

    if (argc > 3) {
        std::string src(argv[3]);
        bool isNum = !src.empty() &&
                     std::all_of(src.begin(), src.end(), ::isdigit);
        if (isNum) {
            cap.open(std::stoi(src));
        } else {
            cap.open(src);   // video file
        }
        if (cap.isOpened()) return cap;
        std::cerr << "[Task8] Could not open '" << src << "'\n";
    }

    // Try device indices 0, 1, 2, 4 in order
    for (int idx : {0, 1, 2, 4}) {
        cap.open(idx);
        if (cap.isOpened()) {
            std::cout << "[Task8] Opened webcam at index " << idx << "\n";
            return cap;
        }
        cap.release();
    }

    return cap;   // still not open — caller checks
}

// ─────────────────────────────────────────────────────────────────────────────
// loadCustomTarget
// ─────────────────────────────────────────────────────────────────────────────

CustomTarget loadCustomTarget(const std::string& imagePath,
                              float physW, float physH)
{
    CustomTarget t;
    t.refImage = cv::imread(imagePath);
    if (t.refImage.empty()) {
        std::cerr << "[Task8] Cannot read reference image: " << imagePath << "\n";
        return t;
    }
    t.physW = physW;
    t.physH = physH;
    t.name  = stemOf(imagePath);

    cv::Mat gray;
    cv::cvtColor(t.refImage, gray, cv::COLOR_BGR2GRAY);

    // CLAHE — improves keypoint detection on low-contrast / low-texture images
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8,8));
    clahe->apply(gray, gray);

    // ORB with high feature count — created once here, reused via stored descriptors
    auto orb = cv::ORB::create(
        4000,    // nFeatures
        1.2f,    // scaleFactor
        8,       // nLevels
        31,      // edgeThreshold
        0,       // firstLevel
        2,       // WTA_K
        cv::ORB::HARRIS_SCORE,
        31,      // patchSize
        20       // fastThreshold — lower = more keypoints on smooth surfaces
    );
    orb->detectAndCompute(gray, cv::noArray(), t.refKps, t.refDesc);

    // Store the ORB detector so detectCustomTarget reuses same params
    t.orb = orb;

    std::cout << "[Task8] Reference '" << t.name << "': "
              << t.refKps.size() << " ORB keypoints\n"
              << "        Image: " << t.refImage.cols << "x" << t.refImage.rows
              << "  World: " << physW << " x " << physH << " units\n";

    if ((int)t.refKps.size() < 50) {
        std::cout << "[Task8] WARNING: Only " << t.refKps.size()
                  << " keypoints found.\n"
                  << "        For better tracking, use a target with:\n"
                  << "          - Lots of text, logos, or fine patterns\n"
                  << "          - High contrast edges\n"
                  << "          - Avoid plain coloured or reflective surfaces\n";
    } else if ((int)t.refKps.size() < 200) {
        std::cout << "[Task8] NOTE: " << t.refKps.size()
                  << " keypoints — tracking may be unstable.\n"
                  << "        A more textured target will give better results.\n";
    }

    return t;
}

// ─────────────────────────────────────────────────────────────────────────────
// detectCustomTarget
// ─────────────────────────────────────────────────────────────────────────────

bool detectCustomTarget(const cv::Mat& frame,
                        const cv::Mat& grayRaw,
                        const CustomTarget& target,
                        const cv::Mat& K,
                        const cv::Mat& D,
                        cv::Mat& rvec,
                        cv::Mat& tvec,
                        std::vector<cv::Point2f>& trackedCorners,
                        int* outMatchCount)
{
    trackedCorners.clear();
    if (outMatchCount) *outMatchCount = 0;
    if (target.refDesc.empty() || target.orb.empty()) return false;

    // ── 1. CLAHE on frame gray (same preprocessing as reference) ─────────────
    cv::Mat gray;
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8,8));
    clahe->apply(grayRaw, gray);

    // ── 2. Detect ORB in frame — reuse same detector as reference ─────────────
    std::vector<cv::KeyPoint> frameKps;
    cv::Mat frameDesc;
    target.orb->detectAndCompute(gray, cv::noArray(), frameKps, frameDesc);

    if (frameDesc.empty() || (int)frameKps.size() < 8) return false;

    // ── 3. kNN match (k=2) + Lowe's ratio test ────────────────────────────────
    // More robust than cross-check: keeps more correct matches on low-texture targets
    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> knnMatches;
    matcher.knnMatch(target.refDesc, frameDesc, knnMatches, 2);

    const float RATIO = 0.75f;   // Lowe's ratio threshold
    std::vector<cv::DMatch> good;
    for (const auto& pair : knnMatches) {
        if (pair.size() == 2 && pair[0].distance < RATIO * pair[1].distance)
            good.push_back(pair[0]);
    }

    if (outMatchCount) *outMatchCount = static_cast<int>(good.size());
    if ((int)good.size() < 8) return false;

    // ── 4. Build correspondence arrays ───────────────────────────────────────
    std::vector<cv::Point2f> refPts, framePts;
    refPts .reserve(good.size());
    framePts.reserve(good.size());
    for (const auto& m : good) {
        refPts  .push_back(target.refKps[m.queryIdx].pt);
        framePts.push_back(frameKps     [m.trainIdx].pt);
    }

    // ── 5. Homography (RANSAC) ────────────────────────────────────────────────
    cv::Mat mask;
    cv::Mat H = cv::findHomography(refPts, framePts, cv::RANSAC, 3.0, mask);
    if (H.empty()) return false;

    int inliers = cv::countNonZero(mask);
    if (outMatchCount) *outMatchCount = inliers;   // show inlier count
    if (inliers < 8) return false;

    // ── 6. Map reference corners through H ───────────────────────────────────
    float rW = static_cast<float>(target.refImage.cols);
    float rH = static_cast<float>(target.refImage.rows);
    std::vector<cv::Point2f> refCorners = {
        {0.f, 0.f}, {rW, 0.f}, {rW, rH}, {0.f, rH}   // TL TR BR BL
    };
    cv::perspectiveTransform(refCorners, trackedCorners, H);

    // ── 7. Sanity checks ──────────────────────────────────────────────────────
    // Area check — reject degenerate homographies
    double area      = cv::contourArea(trackedCorners);
    double frameArea = static_cast<double>(frame.cols * frame.rows);
    if (area < frameArea * 0.003) return false;   // < 0.3% of frame
    if (area > frameArea * 0.98)  return false;   // unrealistically large

    // Convexity check
    std::vector<cv::Point2f> hull;
    cv::convexHull(trackedCorners, hull);
    if ((int)hull.size() != 4) return false;

    // All corners must be inside (or near) the frame
    cv::Rect frameBounds(-50, -50, frame.cols+100, frame.rows+100);
    for (const auto& pt : trackedCorners)
        if (!frameBounds.contains(cv::Point(static_cast<int>(pt.x),
                                            static_cast<int>(pt.y))))
            return false;

    // ── 8. solvePnP ───────────────────────────────────────────────────────────
    float W = target.physW, Ht = target.physH;
    std::vector<cv::Point3f> worldPts = {
        {0.f,   0.f,  0.f},   // TL
        {W,     0.f,  0.f},   // TR
        {W,    -Ht,   0.f},   // BR
        {0.f,  -Ht,   0.f}    // BL
    };

    return cv::solvePnP(worldPts, trackedCorners, K, D,
                        rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
}

// ─────────────────────────────────────────────────────────────────────────────
// drawTargetOverlay
// ─────────────────────────────────────────────────────────────────────────────

void drawTargetOverlay(cv::Mat& frame,
                       const std::vector<cv::Point2f>& corners,
                       const cv::Mat& K,
                       const cv::Mat& D,
                       const cv::Mat& rvec,
                       const cv::Mat& tvec)
{
    if ((int)corners.size() != 4) return;

    // Target boundary
    for (int i = 0; i < 4; ++i)
        cv::line(frame, corners[i], corners[(i+1)%4],
                 cv::Scalar(0, 220, 255), 2, cv::LINE_AA);

    // Corner dots + labels
    const std::string labels[4] = {"TL","TR","BR","BL"};
    const cv::Scalar  colors[4] = {
        {0,255,255}, {0,255,0}, {0,120,255}, {255,80,80}
    };
    for (int i = 0; i < 4; ++i) {
        cv::circle(frame, corners[i], 7, colors[i], cv::FILLED, cv::LINE_AA);
        cv::circle(frame, corners[i], 7, cv::Scalar(0,0,0), 1, cv::LINE_AA);
        cv::Point2f lp = corners[i] + cv::Point2f(10.f, -8.f);
        cv::putText(frame, labels[i], lp, cv::FONT_HERSHEY_SIMPLEX,
                    0.60, cv::Scalar(0,0,0), 3, cv::LINE_AA);
        cv::putText(frame, labels[i], lp, cv::FONT_HERSHEY_SIMPLEX,
                    0.60, colors[i], 1, cv::LINE_AA);
    }

    // Board axes from TL origin
    drawAxes(frame, K, D, rvec, tvec, 0.3f);
}

// ─────────────────────────────────────────────────────────────────────────────
// Virtual objects
// ─────────────────────────────────────────────────────────────────────────────

static std::vector<Line3D> buildPyramidOnTarget(float W, float H)
{
    float cx = W/2.f, cy = -H/2.f;
    float hw = W*0.28f, hh = H*0.28f, ht = W*0.55f;

    cv::Point3f B0(cx-hw,cy-hh,0.f), B1(cx+hw,cy-hh,0.f);
    cv::Point3f B2(cx+hw,cy+hh,0.f), B3(cx-hw,cy+hh,0.f);
    cv::Point3f AP(cx, cy, -ht);

    cv::Scalar cBase(255,220,60), cEdge(0,100,255), cApex(200,60,255);
    std::vector<Line3D> L;
    L.push_back({B0,B1,cBase,2}); L.push_back({B1,B2,cBase,2});
    L.push_back({B2,B3,cBase,2}); L.push_back({B3,B0,cBase,2});
    L.push_back({B0,AP,cEdge,2}); L.push_back({B1,AP,cEdge,2});
    L.push_back({B2,AP,cEdge,2}); L.push_back({B3,AP,cEdge,2});
    float sr=W*0.05f;
    L.push_back({{cx-sr,cy,-ht},{cx+sr,cy,-ht},cApex,2});
    L.push_back({{cx,cy-sr,-ht},{cx,cy+sr,-ht},cApex,2});
    return L;
}

// ─────────────────────────────────────────────────────────────────────────────
// Info panel
// ─────────────────────────────────────────────────────────────────────────────

static void drawInfoPanel(cv::Mat& frame,
                          const std::string& name, bool detected,
                          int matchCount, int kpCount,
                          const cv::Mat& rvec, const cv::Mat& tvec)
{
    const int PX=10, PY=10, PW=250, LH=18, PAD=7;
    std::vector<std::string> lines;
    lines.push_back(detected ? "TARGET FOUND" : "SEARCHING...");
    lines.push_back("Ref: " + name + " (" + std::to_string(kpCount) + " kp)");
    lines.push_back("Inliers: " + std::to_string(matchCount));
    if (detected) {
        lines.push_back("R: " + fmt3(rvec));
        lines.push_back("T: " + fmt3(tvec));
    } else {
        lines.push_back(kpCount < 100
            ? "Low keypoints - use textured target"
            : matchCount < 8
                ? "Not enough matches - show more of target"
                : "Adjust angle / lighting");
    }

    int PH = static_cast<int>(lines.size())*LH + PAD*2;
    cv::Rect safe = cv::Rect(PX,PY,PW,PH) & cv::Rect(0,0,frame.cols,frame.rows);
    if (safe.area() > 0) {
        cv::Mat roi=frame(safe), bg(safe.height,safe.width,CV_8UC3,cv::Scalar(18,18,26));
        cv::addWeighted(roi,0.25,bg,0.75,0,roi);
    }
    cv::rectangle(frame, {PX,PY}, {PX+PW,PY+PH},
                  detected ? cv::Scalar(60,160,60) : cv::Scalar(60,60,160), 1);

    for (int i=0; i<(int)lines.size(); ++i) {
        cv::Scalar col = (i==0)
            ? (detected ? cv::Scalar(80,255,80) : cv::Scalar(100,100,255))
            : (i==(int)lines.size()-1 && !detected)
                ? cv::Scalar(80,140,255)   // hint line in orange-ish
                : cv::Scalar(180,190,210);
        cv::putText(frame, lines[i],
                    {PX+PAD, PY+PAD+(i+1)*LH-3},
                    cv::FONT_HERSHEY_SIMPLEX, 0.40, col, 1, cv::LINE_AA);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// runTask8
// ─────────────────────────────────────────────────────────────────────────────

void runTask8(int argc, char* argv[])
{
    if (argc < 3) {
        std::cout << "=== Task 8: Custom Target AR ===\n"
                  << "Usage:\n"
                  << "  ./ar_project 8 reference.jpg\n"
                  << "  ./ar_project 8 reference.jpg 1          # webcam 1\n"
                  << "  ./ar_project 8 reference.jpg video.mp4  # video file\n\n"
                  << "  reference.jpg — photo of your flat target\n"
                  << "                  (book cover, poster, magazine, box face)\n"
                  << "  Requires: calibration.yml\n";
        return;
    }

    std::string refPath(argv[2]);

    // ── Load calibration ──────────────────────────────────────────────────────
    cv::Mat K, D;
    if (!loadCalibration("calibration.yml", K, D)) return;

    // ── Load reference target ─────────────────────────────────────────────────
    CustomTarget target = loadCustomTarget(refPath, 1.0f, -1.0f);
    if (target.refImage.empty()) return;

    // Auto height from aspect ratio
    target.physH = target.physW *
                   static_cast<float>(target.refImage.rows) /
                   static_cast<float>(target.refImage.cols);

    // Early exit if reference is too poor for reliable tracking
    if ((int)target.refKps.size() < 20) {
        std::cerr << "[Task8] Reference image has too few keypoints to track.\n"
                  << "        Please use a more textured image.\n";
        return;
    }

    // ── Open camera ───────────────────────────────────────────────────────────
    cv::VideoCapture cap = openCameraSafe(argc, argv);
    if (!cap.isOpened()) {
        std::cerr << "[Task8] Cannot open any video source.\n"
                  << "        Try: ./ar_project 8 ref.jpg 1\n";
        return;
    }

    // ── Build virtual objects ─────────────────────────────────────────────────
    std::vector<Line3D> pyramid = buildPyramidOnTarget(target.physW, target.physH);
    std::vector<Line3D> cube    = buildCube(
        target.physW * 0.75f,
       -target.physH * 0.5f,
        target.physW * 0.22f);

    std::cout << "\n=== Task 8: Custom Target AR ===\n"
              << "  Target  : " << target.name
              << " (" << target.refKps.size() << " keypoints)\n"
              << "  World   : " << target.physW << " x " << target.physH << " units\n"
              << "  Objects : pyramid (centre) + cube (right)\n\n"
              << "  s    — save snapshot\n"
              << "  q/ESC — quit\n\n";

    const std::string WIN = "Task 8 - Custom Target AR";
    cv::namedWindow(WIN, cv::WINDOW_AUTOSIZE);

    // Reference thumbnail window
    {
        cv::Mat thumb;
        int tw = 200;
        cv::resize(target.refImage, thumb,
                   cv::Size(tw, tw * target.refImage.rows / target.refImage.cols));
        cv::putText(thumb, "Reference", {4,14},
                    cv::FONT_HERSHEY_SIMPLEX, 0.42,
                    cv::Scalar(0,220,255), 1, cv::LINE_AA);
        cv::imshow("Task 8 - Reference", thumb);
        cv::moveWindow("Task 8 - Reference", 10, 10);
    }

    cv::Mat frame, gray;
    int savedCount = 0;

    while (true) {
        cap >> frame;
        if (frame.empty()) {
            cap.set(cv::CAP_PROP_POS_FRAMES, 0);
            cap >> frame;
            if (frame.empty()) break;
        }

        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        cv::Mat rvec, tvec;
        std::vector<cv::Point2f> trackedCorners;
        int matchCount = 0;
        bool found = detectCustomTarget(frame, gray, target, K, D,
                                        rvec, tvec, trackedCorners,
                                        &matchCount);

        cv::Mat display = frame.clone();

        if (found) {
            drawTargetOverlay(display, trackedCorners, K, D, rvec, tvec);
            drawVirtualObject(display, pyramid, K, D, rvec, tvec);
            drawVirtualObject(display, cube,    K, D, rvec, tvec);
        }

        drawInfoPanel(display, target.name, found, matchCount,
                      static_cast<int>(target.refKps.size()),
                      rvec, tvec);

        drawStatusBar(display,
                      "Task 8 | " + target.name +
                      (found ? " - TRACKED  inliers=" + std::to_string(matchCount)
                             : " - SEARCHING..."),
                      found);

        cv::imshow(WIN, display);

        int key = cv::waitKey(1) & 0xFF;
        if (key == 'q' || key == 27) break;
        if (key == 's') {
            std::string fn = "task8_" + target.name + "_" +
                             std::to_string(++savedCount) + ".png";
            cv::imwrite(fn, display);
            std::cout << "[Task8][SAVED] " << fn << "\n";
        }
    }

    cap.release();
    cv::destroyAllWindows();
}