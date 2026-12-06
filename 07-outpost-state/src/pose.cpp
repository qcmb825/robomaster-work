#include "pose.h"

#include <opencv2/calib3d.hpp>

#include <cmath>
#include <vector>

namespace pose {

CameraCalib taskCamera() {
    CameraCalib c;
    c.K = (cv::Mat_<double>(3, 3) << 1781.053454, 0.0, 510.5751561,
                                    0.0, 1781.686873, 472.9735763,
                                    0.0, 0.0, 1.0);
    c.D = (cv::Mat_<double>(1, 5) << -0.04420740074, -0.1081537096, -0.0006506219039,
                                    0.0002357380215, 0.466737247);
    return c;
}

std::array<cv::Point3f, 4> plateModelPoints() {
    const float hw = static_cast<float>(kPlateWidth / 2.0);
    const float hh = static_cast<float>(kPlateHeight / 2.0);
    return {cv::Point3f(-hw, -hh, 0.0f), cv::Point3f(hw, -hh, 0.0f),
            cv::Point3f(hw, hh, 0.0f), cv::Point3f(-hw, hh, 0.0f)};
}

namespace {

struct Sol {
    cv::Vec3d rvec, tvec;
    double reproj = 0.0;
};

// 求四角点的平均重投影误差
double reprojError(const std::vector<cv::Point3f> &obj, const std::vector<cv::Point2f> &img,
                   const cv::Vec3d &rvec, const cv::Vec3d &tvec, const CameraCalib &calib) {
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvec, tvec, calib.K, calib.D, proj);
    double sum = 0.0;
    for (std::size_t i = 0; i < proj.size(); ++i) {
        const cv::Point2f d = proj[i] - img[i];
        sum += std::sqrt(d.x * d.x + d.y * d.y);
    }
    return sum / static_cast<double>(proj.size());
}

// 用 IPPE 求全部解，过滤 tz<=0 与非有限值
std::vector<Sol> allSolutions(const std::array<cv::Point2f, 4> &corners,
                              const CameraCalib &calib) {
    std::vector<Sol> out;
    const std::vector<cv::Point2f> img(corners.begin(), corners.end());
    const auto model = plateModelPoints();
    const std::vector<cv::Point3f> obj(model.begin(), model.end());

    std::vector<cv::Mat> rvecs, tvecs, reprojErrs;
    int n = 0;
    try {
        n = cv::solvePnPGeneric(obj, img, calib.K, calib.D, rvecs, tvecs, false,
                                cv::SOLVEPNP_IPPE, cv::noArray(), reprojErrs);
    } catch (const cv::Exception &) {
        return out;
    }
    if (n <= 0) {
        return out;
    }

    for (int i = 0; i < n; ++i) {
        cv::Vec3d rv, tv;
        if (rvecs[static_cast<std::size_t>(i)].total() == 3) {
            rv = cv::Vec3d(rvecs[static_cast<std::size_t>(i)].at<double>(0),
                           rvecs[static_cast<std::size_t>(i)].at<double>(1),
                           rvecs[static_cast<std::size_t>(i)].at<double>(2));
        } else {
            cv::Mat rvMat;
            rvecs[static_cast<std::size_t>(i)].convertTo(rvMat, CV_64F);
            cv::Rodrigues(rvMat, rv);
        }
        tv = cv::Vec3d(tvecs[static_cast<std::size_t>(i)].at<double>(0),
                       tvecs[static_cast<std::size_t>(i)].at<double>(1),
                       tvecs[static_cast<std::size_t>(i)].at<double>(2));

        if (!std::isfinite(tv[0]) || !std::isfinite(tv[1]) || !std::isfinite(tv[2])) {
            continue;
        }
        if (tv[2] <= 0.0) {
            continue; // 板必须在相机前方
        }
        Sol s;
        s.rvec = rv;
        s.tvec = tv;
        s.reproj = reprojError(obj, img, rv, tv, calib);
        out.push_back(s);
    }
    return out;
}

void fill(PoseResult &r, const Sol &s) {
    r.pnpValid = true;
    r.rvec = s.rvec;
    r.tvec = s.tvec;
    r.reprojPx = s.reproj;
    r.distanceRaw = std::sqrt(s.tvec[0] * s.tvec[0] + s.tvec[1] * s.tvec[1] +
                              s.tvec[2] * s.tvec[2]);
    r.failReason = "";
}

} // namespace

PoseResult solvePlatePose(const std::array<cv::Point2f, 4> &corners,
                          const CameraCalib &calib) {
    PoseResult result;
    std::vector<Sol> sols = allSolutions(corners, calib);
    result.solutionCount = static_cast<int>(sols.size());
    if (sols.empty()) {
        result.failReason = "no valid solution (tz<=0 or solver failed)";
        return result;
    }
    // 取重投影误差最小的
    std::size_t best = 0;
    for (std::size_t i = 1; i < sols.size(); ++i) {
        if (sols[i].reproj < sols[best].reproj) {
            best = i;
        }
    }
    if (sols.size() >= 2) {
        std::size_t second = (best == 0) ? 1 : 0;
        for (std::size_t i = 0; i < sols.size(); ++i) {
            if (i != best && sols[i].reproj < sols[second].reproj) {
                second = i;
            }
        }
        result.secondBestTvecDist = cv::norm(sols[second].tvec - sols[best].tvec);
    }
    fill(result, sols[best]);
    return result;
}

PoseResult solvePlatePoseSequential(const std::array<cv::Point2f, 4> &corners,
                                    const CameraCalib &calib, const cv::Vec3d &prevTvec,
                                    bool hasPrev, double maxReprojPx) {
    PoseResult result;
    std::vector<Sol> sols = allSolutions(corners, calib);
    result.solutionCount = static_cast<int>(sols.size());
    if (sols.empty()) {
        result.failReason = "no valid solution (tz<=0 or solver failed)";
        return result;
    }

    // 候选只保留重投影误差可接受的
    std::vector<std::size_t> cand;
    for (std::size_t i = 0; i < sols.size(); ++i) {
        if (sols[i].reproj <= maxReprojPx) {
            cand.push_back(i);
        }
    }
    if (cand.empty()) {
        result.failReason = "all solutions exceed reprojection threshold";
        return result;
    }

    std::size_t best = cand.front();
    if (hasPrev && cand.size() > 1) {
        // 选与上一帧 tvec 最接近的解——这能消除镜像解导致的深度跳变
        double bestD = cv::norm(sols[best].tvec - prevTvec);
        for (std::size_t idx : cand) {
            const double d = cv::norm(sols[idx].tvec - prevTvec);
            if (d < bestD) {
                bestD = d;
                best = idx;
            }
        }
    } else {
        for (std::size_t idx : cand) {
            if (sols[idx].reproj < sols[best].reproj) {
                best = idx;
            }
        }
    }

    if (cand.size() >= 2) {
        std::size_t second = (cand[0] == best) ? cand[1] : cand[0];
        for (std::size_t idx : cand) {
            if (idx != best && cv::norm(sols[idx].tvec - sols[best].tvec) <
                                   cv::norm(sols[second].tvec - sols[best].tvec)) {
                second = idx;
            }
        }
        result.secondBestTvecDist = cv::norm(sols[second].tvec - sols[best].tvec);
    }
    fill(result, sols[best]);
    return result;
}

} // namespace pose
