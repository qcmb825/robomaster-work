#include "state_estimator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace state {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double wrapPi(double a) {
    while (a >= kPi) a -= kTwoPi;
    while (a < -kPi) a += kTwoPi;
    return a;
}

cv::Vec3d axisFrom(const std::array<double, 2> &ab) {
    const double alpha = ab[0], beta = ab[1];
    return cv::Vec3d(std::sin(beta) * std::cos(alpha), std::cos(beta),
                     std::sin(beta) * std::sin(alpha));
}

} // namespace

void StateEstimator::axisBasis(const cv::Vec3d &aIn, cv::Vec3d &e0, cv::Vec3d &e90) {
    const cv::Vec3d a = aIn / cv::norm(aIn);
    cv::Vec3d x(1, 0, 0);
    cv::Vec3d proj = x - (x.dot(a)) * a;
    if (cv::norm(proj) < 1e-6) {
        cv::Vec3d z(0, 0, 1);
        proj = z - (z.dot(a)) * a;
    }
    e0 = proj / cv::norm(proj);
    e90 = a.cross(e0);
}

cv::Vec3d StateEstimator::canonicalAxis(cv::Vec3d a) {
    a /= cv::norm(a);
    const double th = 1e-6;
    // 按 a_y, a_x, a_z 顺序检查，第一个绝对值 > 1e-6 的分量取负
    if (std::abs(a[1]) > th) {
        if (a[1] > 0) a = -a;
        return a;
    }
    if (std::abs(a[0]) > th) {
        if (a[0] > 0) a = -a;
        return a;
    }
    if (a[2] > 0) a = -a;
    return a;
}

StateEstimator::StateEstimator(const Params &p) : p_(p) {}

double StateEstimator::layerHeight(int layer) const {
    // 用最近一次拟合得到的 layer -> plate 映射
    const int plate = fit_.layerToPlate[(layer >= 0 && layer <= 2) ? layer : 1];
    if (plate == 0) return p_.hMinus;
    if (plate == 2) return p_.hPlus;
    return p_.hMiddle;
}

double StateEstimator::layerDelta(int layer, int mapChoice) const {
    // 同上：delta 取决于该层是 minus 还是 plus
    const int plate = fit_.layerToPlate[(layer >= 0 && layer <= 2) ? layer : 1];
    if (plate == 1) return 0.0;
    const double d = kTwoPi / 3.0;
    const double s = (plate == 0) ? -1.0 : 1.0;               // minus 为负
    return (mapChoice == 0) ? s * d : -s * d;
}

// 按 s=(p-C)·a 的符号决定每层对应哪块物理板（题目要求的 plate_id 判据）
void StateEstimator::resolveLayerToPlate(const std::vector<cv::Vec3d> &P,
                                        const std::vector<int> &L, const cv::Vec3d &C,
                                        const cv::Vec3d &a) {
    std::array<double, 3> sumS{0, 0, 0};
    std::array<int, 3> cntS{0, 0, 0};
    for (std::size_t i = 0; i < P.size(); ++i) {
        if (L[i] < 0 || L[i] > 2) continue;
        sumS[static_cast<std::size_t>(L[i])] += (P[i] - C).dot(a);
        cntS[static_cast<std::size_t>(L[i])]++;
    }
    std::array<double, 3> meanS{0, 0, 0};
    for (int i = 0; i < 3; ++i) {
        meanS[static_cast<std::size_t>(i)] =
            cntS[static_cast<std::size_t>(i)] > 0
                ? sumS[static_cast<std::size_t>(i)] / cntS[static_cast<std::size_t>(i)]
                : 0.0;
    }
    // 按 meanS 从小到大排：最负 -> minus(0)，中间 -> middle(1)，最正 -> plus(2)
    std::array<int, 3> idx{0, 1, 2};
    std::sort(idx.begin(), idx.end(),
              [&](int x, int y) { return meanS[static_cast<std::size_t>(x)] <
                                         meanS[static_cast<std::size_t>(y)]; });
    std::array<int, 3> mapping{0, 1, 2};
    mapping[static_cast<std::size_t>(idx[0])] = 0; // 最负 = minus
    mapping[static_cast<std::size_t>(idx[1])] = 1; // 中间 = middle
    mapping[static_cast<std::size_t>(idx[2])] = 2; // 最正 = plus
    fit_.layerToPlate = mapping;
}

// 用 ty 的三峰把观测分成三层（1D k-means, k=3）
void StateEstimator::assignLayers(std::vector<Observation> &obs) {
    std::vector<double> tys;
    tys.reserve(window_.size() + obs.size());
    for (const auto &o : window_) tys.push_back(o.p[1]);
    for (const auto &o : obs) tys.push_back(o.p[1]);
    if (tys.size() < 6) {
        for (auto &o : obs) o.layer = 1;
        return;
    }

    const auto mm = std::minmax_element(tys.begin(), tys.end());
    const double lo = *mm.first, hi = *mm.second;
    if (hi - lo < 2.0 * p_.layerSplitM) {
        for (auto &o : obs) o.layer = 1; // 只有一层
        return;
    }

    std::array<double, 3> c{lo, 0.5 * (lo + hi), hi};
    std::array<double, 3> sum;
    std::array<int, 3> cnt;
    for (int it = 0; it < 40; ++it) {
        sum = {0, 0, 0};
        cnt = {0, 0, 0};
        for (double v : tys) {
            int k = 0;
            double bd = std::abs(v - c[0]);
            for (int j = 1; j < 3; ++j) {
                const double d = std::abs(v - c[j]);
                if (d < bd) { bd = d; k = j; }
            }
            sum[k] += v;
            cnt[k]++;
        }
        for (int j = 0; j < 3; ++j) {
            if (cnt[j] > 0) c[j] = sum[j] / cnt[j];
        }
    }
    std::sort(c.begin(), c.end());
    layerCenterTy_ = c;
    layerCount_ = 3;

    for (auto &o : obs) {
        int k = 0;
        double bd = std::abs(o.p[1] - c[0]);
        for (int j = 1; j < 3; ++j) {
            const double d = std::abs(o.p[1] - c[j]);
            if (d < bd) { bd = d; k = j; }
        }
        o.layer = k;
    }
}

void StateEstimator::pruneWindow(int frameId) {
    while (!window_.empty() && frameId - window_.front().frameId > p_.windowFrames) {
        window_.pop_front();
    }
}

bool StateEstimator::checkInitCondition(const std::vector<Observation> &) const {
    // 统计窗口内三层观测数、时间跨度
    std::array<int, 3> cnt{0, 0, 0};
    std::array<double, 3> tmin{1e18, 1e18, 1e18}, tmax{-1e18, -1e18, -1e18};
    for (const auto &o : window_) {
        if (o.layer < 0 || o.layer > 2) continue;
        cnt[o.layer]++;
        tmin[o.layer] = std::min(tmin[o.layer], o.t);
        tmax[o.layer] = std::max(tmax[o.layer], o.t);
    }
    for (int i = 0; i < 3; ++i) {
        if (cnt[i] < p_.minObsPerLayer) return false;
        if (tmax[i] - tmin[i] < p_.minTimeSpanSec) return false;
    }
    // 相位跨度在 fitWindow 里算（需要展开），这里先放行
    return true;
}

FitParams StateEstimator::fitWindow() {
    FitParams out;
    if (window_.size() < 12) return out;

    const int n = static_cast<int>(window_.size());
    std::vector<cv::Vec3d> P(n);
    std::vector<double> T(n);
    std::vector<int> L(n);
    for (int i = 0; i < n; ++i) {
        P[i] = window_[i].p;
        T[i] = window_[i].t;
        L[i] = (window_[i].layer < 0) ? 1 : window_[i].layer;
    }
    const double t0 = *std::min_element(T.begin(), T.end());
    // 相位展开的角速度先验：优先用上一次拟合结果（避免每次重拟合都从全局先验重新展开、
    // 出现整圈错位），首次才用由相邻差分测得的固定先验。
    const double omegaUnwrap = (fit_.ok && std::abs(fit_.omega) > 1e-3) ? fit_.omega : p_.omegaPrior;

    // 初值：重心 + 竖直轴
    cv::Vec3d C0(0, 0, 0);
    for (const auto &p : P) C0 += p;
    C0 *= (1.0 / n);
    cv::Vec3d a0(0.05, 0.97, 0.25);
    a0 /= cv::norm(a0);

    const double alpha0 = std::atan2(a0[2], a0[0]);
    const double beta0 = std::acos(std::max(-1.0, std::min(1.0, a0[1])));

    // 用初值定 layer -> 物理板 的映射（a0 近似竖直，s 的符号足以区分三层）
    resolveLayerToPlate(P, L, C0, a0);

    std::array<int, 3> cnt{0, 0, 0};
    for (int l : L) if (l >= 0 && l <= 2) cnt[l]++;

    double bestRmse = 1e18;
    int bestMap = -1;
    FitParams best;

    for (int mapChoice = 0; mapChoice < 2; ++mapChoice) {
        // --- 相位展开（用 omega 先验）---
        cv::Vec3d e0, e90;
        axisBasis(a0, e0, e90);
        std::vector<double> th(n);
        for (int i = 0; i < n; ++i) {
            const cv::Vec3d v = P[i] - C0;
            th[i] = std::atan2(v.dot(e90), v.dot(e0)) - layerDelta(L[i], mapChoice);
        }
        for (int i = 1; i < n; ++i) {
            const double dt = T[i] - T[i - 1];
            const double pred = th[i - 1] + omegaUnwrap * dt;
            th[i] = pred + wrapPi(th[i] - pred);
        }
        // theta0 / omega 初值（最小二乘）
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < n; ++i) {
            const double x = T[i] - t0;
            sx += x; sy += th[i]; sxx += x * x; sxy += x * th[i];
        }
        const double den = n * sxx - sx * sx;
        double omega0 = (std::abs(den) > 1e-12) ? (n * sxy - sx * sy) / den : omegaUnwrap;
        double theta00 = (sy - omega0 * sx) / n;

        // --- 参数 x = [Cx,Cy,Cz,alpha,beta,theta0,omega] ---
        std::array<double, 7> x{C0[0], C0[1], C0[2], alpha0, beta0, theta00, omega0};

        auto predict = [&](const std::array<double, 7> &xx, int i) {
            const cv::Vec3d C(xx[0], xx[1], xx[2]);
            const cv::Vec3d a = axisFrom({xx[3], xx[4]});
            cv::Vec3d ee0, ee90;
            axisBasis(a, ee0, ee90);
            const double theta = xx[5] + xx[6] * (T[i] - t0);
            const double ang = theta + layerDelta(L[i], mapChoice);
            const double h = layerHeight(L[i]);
            return C + h * a + p_.R * (std::cos(ang) * ee0 + std::sin(ang) * ee90);
        };

        // Huber 权重的 IRLS
        std::vector<double> w(n, 1.0);
        std::array<double, 7> xBest = x;
        double bestCost = 1e18;

        for (int round = 0; round < std::max(1, p_.irlsRounds); ++round) {
            // 残差（3n）
            auto resid = [&](const std::array<double, 7> &xx, std::vector<double> &r) {
                r.assign(3 * n, 0.0);
                for (int i = 0; i < n; ++i) {
                    const cv::Vec3d d = P[i] - predict(xx, i);
                    for (int k = 0; k < 3; ++k) r[3 * i + k] = d[k] * w[i];
                }
            };

            double lambda = 1e-3;
            std::vector<double> r;
            resid(x, r);
            double cost = 0;
            for (double v : r) cost += v * v;

            for (int it = 0; it < 120; ++it) {
                // 数值雅可比 7 列
                std::array<std::array<double, 7>, 7> JtJ{};
                std::array<double, 7> Jtr{};
                for (auto &row : JtJ) row.fill(0.0);
                Jtr.fill(0.0);

                std::vector<std::vector<double>> J(7);
                for (int j = 0; j < 7; ++j) {
                    std::array<double, 7> xp = x;
                    const double hstep = 1e-6 * std::max(1.0, std::abs(x[j]));
                    xp[j] += hstep;
                    std::vector<double> rp;
                    resid(xp, rp);
                    J[j].resize(3 * n);
                    for (int k = 0; k < 3 * n; ++k) J[j][k] = (rp[k] - r[k]) / hstep;
                }
                for (int a = 0; a < 7; ++a) {
                    for (int b = 0; b < 7; ++b) {
                        double s = 0;
                        for (int k = 0; k < 3 * n; ++k) s += J[a][k] * J[b][k];
                        JtJ[a][b] = s;
                    }
                    double s = 0;
                    for (int k = 0; k < 3 * n; ++k) s += J[a][k] * r[k];
                    Jtr[a] = s;
                }

                bool improved = false;
                for (int t = 0; t < 12; ++t) {
                    cv::Mat A(7, 7, CV_64F), bk(7, 1, CV_64F), sol;
                    for (int a = 0; a < 7; ++a) {
                        for (int b = 0; b < 7; ++b) {
                            A.at<double>(a, b) = JtJ[a][b] + (a == b ? lambda * (JtJ[a][a] + 1e-12) : 0.0);
                        }
                        bk.at<double>(a, 0) = -Jtr[a];
                    }
                    if (!cv::solve(A, bk, sol, cv::DECOMP_CHOLESKY)) {
                        lambda *= 10;
                        continue;
                    }
                    std::array<double, 7> xn = x;
                    for (int a = 0; a < 7; ++a) xn[a] += sol.at<double>(a, 0);
                    std::vector<double> rn;
                    resid(xn, rn);
                    double cn = 0;
                    for (double v : rn) {
                        if (!std::isfinite(v)) { cn = 1e18; break; }
                        cn += v * v;
                    }
                    if (cn < cost) {
                        x = xn;
                        r = rn;
                        cost = cn;
                        lambda = std::max(lambda / 3.0, 1e-12);
                        improved = true;
                        break;
                    }
                    lambda *= 10;
                }
                if (!improved) break;
            }

            if (cost < bestCost) {
                bestCost = cost;
                xBest = x;
            }

            // 更新 Huber 权重
            std::vector<double> err(n);
            for (int i = 0; i < n; ++i) {
                err[i] = cv::norm(P[i] - predict(x, i));
            }
            std::vector<double> tmp = err;
            std::nth_element(tmp.begin(), tmp.begin() + tmp.size() / 2, tmp.end());
            const double med = tmp[tmp.size() / 2];
            std::vector<double> dev(n);
            for (int i = 0; i < n; ++i) dev[i] = std::abs(err[i] - med);
            std::nth_element(dev.begin(), dev.begin() + dev.size() / 2, dev.end());
            const double s = 1.4826 * dev[dev.size() / 2] + 1e-6;
            const double kk = 1.5 * s;
            for (int i = 0; i < n; ++i) {
                w[i] = (err[i] <= kk) ? 1.0 : kk / std::max(err[i], 1e-9);
            }
        }

        // 未加权的 RMSE（题目要求）
        double sum2 = 0;
        for (int i = 0; i < n; ++i) {
            const double e = cv::norm(P[i] - predict(xBest, i));
            sum2 += e * e;
        }
        const double rmse = std::sqrt(sum2 / n);

        FitParams f;
        f.ok = true;
        f.C = cv::Vec3d(xBest[0], xBest[1], xBest[2]);
        f.axis = canonicalAxis(axisFrom({xBest[3], xBest[4]}));
        f.theta0 = xBest[5];
        f.omega = xBest[6];
        f.t0 = t0;
        f.rmse = rmse;
        f.usedObs = n;
        f.layerCount = cnt;

        // 每层相位跨度（展开后 max-min）
        cv::Vec3d e0f, e90f;
        axisBasis(f.axis, e0f, e90f);
        for (int l = 0; l < 3; ++l) {
            std::vector<double> thl;
            for (int i = 0; i < n; ++i) {
                if (L[i] != l) continue;
                const cv::Vec3d v = P[i] - f.C;
                thl.push_back(std::atan2(v.dot(e90f), v.dot(e0f)) - layerDelta(l, mapChoice));
            }
            if (thl.size() < 2) { f.phaseSpanDeg[l] = 0; continue; }
            for (std::size_t i = 1; i < thl.size(); ++i) {
                thl[i] = thl[i - 1] + wrapPi(thl[i] - thl[i - 1]);
            }
            f.phaseSpanDeg[l] = (thl.back() - thl.front()) * 180.0 / kPi;
        }

        if (mapChoice == 0) {
            f.rmseA = rmse;
            best = f;
            bestRmse = rmse;
            bestMap = 0;
        } else {
            f.rmseB = rmse;
            best.rmseB = rmse;
            if (rmse < bestRmse) {
                const double rA = best.rmseA;
                best = f;
                best.rmseA = rA;
                best.rmseB = rmse;
                bestRmse = rmse;
                bestMap = 1;
            }
        }
    }

    best.mapChoice = bestMap;
    best.rmse = bestRmse;
    // 映射选择条件：RMSE_min < RMSE_max 且 RMSE_min <= 0.9 * RMSE_max
    const double lo = std::min(best.rmseA, best.rmseB);
    const double hi = std::max(best.rmseA, best.rmseB);
    out = best;
    out.ok = (hi > 1e-9) && (lo < hi) && (lo <= 0.9 * hi);
    return out;
}

FrameOutput StateEstimator::update(int frameId, double t, std::vector<Observation> &obsIn,
                                   bool masked) {
    FrameOutput out;
    out.omega = fit_.ok ? fit_.omega : 0.0;

    if (masked) {
        out.status = "masked";
        out.hasState = false;
        return out;
    }

    // ---- 1. 质量筛选（题目允许增加筛选，规则写入说明）----
    std::vector<Observation> good;
    for (const auto &o : obsIn) {
        const double d = cv::norm(o.p);
        if (o.reprojPx <= p_.maxReprojPx && d >= p_.minDistanceM && d <= p_.maxDistanceM) {
            good.push_back(o);
        }
    }
    assignLayers(good);
    for (const auto &o : good) window_.push_back(o);
    pruneWindow(frameId);

    // 回填 layer（同一候选按 candidateId 对应）
    for (auto &o : obsIn) {
        for (const auto &g : good) {
            if (g.candidateId == o.candidateId) {
                o.layer = g.layer;
                break;
            }
        }
    }

    auto markPlateIds = [&](std::vector<Observation> &list) {
        // 板号判据按题目：s=(p-C)·a 相对中间层的位置。
        // 但纯几何判据在层边界会抖动（s 接近 +-0.051 时噪声就能翻转板号），
        // 而一块板相邻帧的位移只有 R*omega/fps ≈ 0.011 m，所以这里加一条时序一致性：
        // 若本帧位置与上一帧某板的观测位置足够接近（<0.06 m），直接沿用那个板号；
        // 真换板时位置会跳 >0.1 m，仍由 s 判据决定。
        constexpr double kContinuityRadius = 0.06;
        for (auto &o : list) {
            if (!fit_.ok) {
                o.plateId = "unknown";
                continue;
            }
            const double s = (o.p - fit_.C).dot(fit_.axis);

            // 物理约束：三块板的 s 只能落在 {-0.102, 0, +0.102} 附近。
            // 偏离最近的层超过 0.06 m 的候选不是这三块板（远处红弧被误配成板的情况），
            // 直接判 unknown 并排除出状态估计/距离滤波。
            const double hs[3] = {p_.hMinus, p_.hMiddle, p_.hPlus};
            double dev = 1e9;
            for (double h : hs) dev = std::min(dev, std::abs(s - h));
            if (dev > 0.06) {
                o.plateId = "unknown";
                continue;
            }

            std::string byS = (s < -0.051) ? "minus" : ((s > 0.051) ? "plus" : "middle");

            int bestPrev = -1;
            double bestD = kContinuityRadius;
            for (int k = 0; k < 3; ++k) {
                if (!prevPlateValid_[static_cast<std::size_t>(k)]) continue;
                const double d = cv::norm(o.p - prevPlatePos_[static_cast<std::size_t>(k)]);
                if (d < bestD) {
                    bestD = d;
                    bestPrev = k;
                }
            }
            if (bestPrev == 0) o.plateId = "minus";
            else if (bestPrev == 1) o.plateId = "middle";
            else if (bestPrev == 2) o.plateId = "plus";
            else o.plateId = byS;
        }
    };

    if (good.empty()) {
        out.status = "no_observation";
        markPlateIds(obsIn);
        return out;
    }

    // ---- 2. 初始化 / 更新 ----
    bool justInit = false;
    if (!initialized_) {
        if (!checkInitCondition(good)) {
            out.status = "initializing";
            markPlateIds(obsIn);
            return out;
        }
        FitParams f = fitWindow();
        bool spanOk = f.ok;
        for (int l = 0; l < 3 && spanOk; ++l) {
            if (std::abs(f.phaseSpanDeg[static_cast<std::size_t>(l)]) < p_.minPhaseSpanDeg) {
                spanOk = false;
            }
        }
        if (!spanOk) {
            // 有候选但模型条件未满足；若连分层都不可靠则标 association_uncertain
            out.status = (layerCount_ >= 3) ? "initializing" : "association_uncertain";
            markPlateIds(obsIn);
            return out;
        }
        fit_ = f;
        firstFit_ = f;
        initialized_ = true;
        segmentId_ = 0;
        lastRefitFrame_ = frameId;
        justInit = true;
    } else if (frameId - lastRefitFrame_ >= p_.refitIntervalFrames) {
        FitParams f = fitWindow();
        if (f.ok) fit_ = f;
        lastRefitFrame_ = frameId;
    }

    markPlateIds(obsIn);

    // ---- 3. 同一帧同一物理板最多一个候选用于状态估计/距离滤波 ----
    // 注意：必须按 plate_id（由 s=(p-C)·a 判定）分组，而不是按 ty 分层号——
    // 两者在边界处可能不一致，按层分组会漏掉"同一板两个候选都 used"的情况。
    std::array<int, 3> bestIdx{{-1, -1, -1}}; // 0=minus,1=middle,2=plus
    for (int k = 0; k < static_cast<int>(obsIn.size()); ++k) {
        auto &o = obsIn[static_cast<std::size_t>(k)];
        if (o.reprojPx > p_.maxReprojPx) continue;
        int plate;
        if (o.plateId == "minus") plate = 0;
        else if (o.plateId == "middle") plate = 1;
        else if (o.plateId == "plus") plate = 2;
        else continue; // unknown 不参与
        if (bestIdx[static_cast<std::size_t>(plate)] < 0 ||
            o.reprojPx < obsIn[static_cast<std::size_t>(bestIdx[static_cast<std::size_t>(plate)])].reprojPx) {
            bestIdx[static_cast<std::size_t>(plate)] = k;
        }
    }

    for (int pl = 0; pl < 3; ++pl) {
        if (bestIdx[static_cast<std::size_t>(pl)] >= 0) {
            auto &o = obsIn[static_cast<std::size_t>(bestIdx[static_cast<std::size_t>(pl)])];
            const double dist = cv::norm(o.p); // distance_raw
            o.distanceFiltered = distFilters_[static_cast<std::size_t>(pl)].update(t, dist, true);
            o.hasFiltered = true;
            o.usedForDistance = true;
            o.usedForState = true;
        } else {
            // 该板本帧无测量：滤波状态保持，输出留空
            (void)distFilters_[static_cast<std::size_t>(pl)].update(t, 0.0, false);
        }
    }

    // ---- 4. theta：同段内连续展开，新段首帧取 [-pi, pi) ----
    const double thetaRaw = fit_.theta0 + fit_.omega * (t - fit_.t0);
    double theta;
    if (justInit) {
        theta = wrapPi(thetaRaw);
    } else {
        theta = lastThetaUnwrapped_ + wrapPi(thetaRaw - lastThetaUnwrapped_);
    }
    lastThetaUnwrapped_ = theta;
    lastThetaFrameT_ = t;

    out.status = "valid";
    out.segmentId = segmentId_;
    out.hasState = true;
    out.C = fit_.C;
    out.axis = fit_.axis;
    axisBasis(fit_.axis, out.e0, out.e90);
    out.omega = fit_.omega;
    out.theta = theta;

    // primary_plate_id：used_for_state 且板号已知的候选中重投影误差最小者
    double bestRep = 1e18;
    for (const auto &o : obsIn) {
        if (o.usedForState && o.plateId != "unknown" && o.reprojPx < bestRep) {
            bestRep = o.reprojPx;
            out.primaryPlate = o.plateId;
        }
    }

    // 记录本帧各板位置，供下一帧的板号时序一致性使用
    for (int k = 0; k < 3; ++k) {
        prevPlateValid_[static_cast<std::size_t>(k)] = false;
    }
    for (const auto &o : obsIn) {
        if (!o.usedForState) continue;
        int k = (o.plateId == "minus") ? 0 : (o.plateId == "middle" ? 1 : (o.plateId == "plus" ? 2 : -1));
        if (k < 0) continue;
        prevPlatePos_[static_cast<std::size_t>(k)] = o.p;
        prevPlateValid_[static_cast<std::size_t>(k)] = true;
    }
    return out;
}

} // namespace state


