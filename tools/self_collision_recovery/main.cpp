#include "pose.hpp"
#include "route.hpp"
#include "motion_control_pkg/miracle_m_algo.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcutils/logging.h>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <numeric>

namespace fs = std::filesystem;
using namespace recovery_probe;
using Clock = std::chrono::steady_clock;
using Models = std::vector<std::unique_ptr<MiracleMAlgo>>;

namespace {
constexpr bool left = true;
constexpr double period = sample_period;
constexpr double tcp_z_m = 0.159; // Local left-arm launch calibration, in the model end frame.

void require(bool pass, const std::string& message) {
    if (!pass) throw std::runtime_error(message);
}

Json::Value array(const Q& q) {
    Json::Value out(Json::arrayValue);
    for (const double value : q) out.append(value);
    return out;
}

void writeJson(const fs::path& path, const Json::Value& value) {
    std::ofstream out(path);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << value << '\n';
}

Q referenceState(const fs::path& root) {
    std::ifstream in(root / "src/motion_control_pkg/test/fixtures/ik_recovery_failures.json");
    Json::Value fixtures;
    in >> fixtures;
    for (const auto& fixture : fixtures) {
        if (fixture["name"].asString() != "left_arm_pose__failure_0") continue;
        Q q;
        for (const auto& value : fixture["start_q"]) q.push_back(value.asDouble());
        return q;
    }
    throw std::runtime_error("reference start fixture missing");
}

struct Trial {
    RouteResult route{};
    Json::Value log;
};

// Each task owns one model for FK, geometry and IK. No mutable Pinocchio/Coal
// state crosses threads. Join all workers before inspecting or reusing the models.
template<class Work>
Trial parallelStage(Models& models, unsigned count, Clock::time_point deadline,
                    Json::Value& trace, Work work) {
    std::atomic<unsigned> next{0};
    std::atomic<bool> done{false};
    std::vector<Trial> trials(count);
    Trial winner;
    std::mutex winner_mutex;
    std::vector<std::future<void>> running;
    for (auto& entry : models) {
        auto& model = *entry;
        running.emplace_back(std::async(std::launch::async, [&model, &next, &done, count, deadline,
                                     &trials, &winner, &winner_mutex, &work] {
            const auto stop = [&] {return done.load() || Clock::now() >= deadline;};
            motion_control_pkg::motion::IkPlanningStopScope cancel(stop);
            while (!stop()) {
                const unsigned id = next.fetch_add(1);
                if (id >= count) return;
                auto& trial = trials[id];
                const auto started = Clock::now();
                trial = work(model, id, stop);
                trial.log["attempt"] = id;
                trial.log["ms"] = std::chrono::duration<double, std::milli>(Clock::now()-started).count();
                trial.log["reason"] = trial.route.reason;
                trial.log["valid_route"] = trial.route.ok;
                if (trial.route.ok) {
                    std::lock_guard<std::mutex> guard(winner_mutex);
                    if (!stop()) {
                        winner.route = std::move(trial.route);
                        winner.log = trial.log;
                        done.store(true);
                    }
                    return;
                }
            }
        }));
    }
    for (auto& thread : running) thread.get();
    for (const auto& trial : trials) if (!trial.log.isNull()) trace.append(trial.log);
    return winner;
}

void exportRoute(const fs::path& out, const std::string& stem, const pinocchio::Model& model,
                 const Trial& winner, Json::Value& report) {
    require(winner.route.ok && winner.route.samples.size() >= 2, "no accepted route for "+stem);
    std::vector<std::string> names(model.nq);
    for (pinocchio::JointIndex j=1; j<model.joints.size(); ++j) {
        require(model.joints[j].nq()==1, "non-scalar model joint");
        names.at(model.joints[j].idx_q()) = model.names[j];
    }
    std::ofstream csv(out / (stem+".csv"));
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv << std::setprecision(17) << "time_s";
    for (const auto& name : names) csv << ',' << name;
    csv << '\n';
    for (std::size_t i=0; i<winner.route.samples.size(); ++i) {
        const auto& q = winner.route.samples[i];
        require(q.size()==names.size(), "full state size mismatch");
        csv << i*period;
        for (const double value : q) csv << ',' << value;
        csv << '\n';
    }
    csv.close();
    report["winner"] = winner.log;
    report["command_samples"] = Json::UInt64(winner.route.samples.size());
    report["end_q"] = array(winner.route.samples.back());
    report["production_checks"] = Json::UInt64(winner.route.checks);
    writeJson(out / (stem+".json"), report);
}

Q armOf(MiracleMAlgo& model, const Q& q) {
    Q arm;
    require(model.extractSingleArmJoints(left,q,arm), "cannot extract active arm");
    return arm;
}

// Both MoveP triggers enter this state machine: a colliding first IK result
// skips fixed-goal attempts; a legal first IK result exhausts those first.
Trial recover(Models& models, const Q& start, const Q& target, const Eigen::Isometry3d* end,
              Json::Value& report, const std::vector<unsigned>& fixed_seeds) {
    auto& algo = *models.front();
    require(algo.isFullQValid(algo.toEigenConfig(start)), "fixture start invalid");
    const auto started = Clock::now();
    const auto deadline = started + std::chrono::seconds(20);
    const bool target_valid = algo.isFullQValid(algo.toEigenConfig(target));
    report["target_valid"] = target_valid;
    report["case"] = end ? "movep" : "movej";
    report["arm"] = "left";
    report["workers"] = static_cast<unsigned>(models.size());
    report["tcp_offset_xyz"] = array({0,0,tcp_z_m});
    report["start_q"] = array(start);
    report["target_q"] = array(target);
    if (end) {
        const Eigen::Isometry3d tcp = (*end) * Eigen::Translation3d(0.,0.,tcp_z_m);
        for (int r=0;r<4;++r) {
            Json::Value row(Json::arrayValue);
            for (int c=0;c<4;++c) row.append(tcp.matrix()(r,c));
            report["target_tcp_matrix"].append(row);
        }
    }
    Trial winner;
    if (target_valid) {
        const auto arm = armOf(algo,target);
        winner.route = directRoute(algo,left,start,arm,[&]{return Clock::now() >= deadline;});
        report["direct_result"] = winner.route.reason;
        if (!winner.route.ok) {
            if (winner.route.reason != "self_collision") return winner;
            report["original_collision_q"] = array(winner.route.first_invalid_full);
            report["direct_first_invalid"] = Json::UInt64(winner.route.first_invalid);
            // Keep time for alternate IK even when every fixed-goal search times out.
            const auto fixed_deadline = end ? started + std::chrono::seconds(8) : deadline;
            winner = parallelStage(models,fixed_seeds.size(),fixed_deadline,report["fixed_attempts"],
                [&](MiracleMAlgo& worker, unsigned i, const auto& stop) {
                    Trial trial;
                    trial.log["route_seed"] = fixed_seeds[i];
                    trial.route = detourRoute(worker,left,start,arm,fixed_seeds[i],stop);
                    return trial;
                });
        }
    }
    if (!winner.route.ok && end) {
        const auto& requested = *end;
        winner = parallelStage(models,48,deadline,report["alternative_attempts"],
            [&](MiracleMAlgo& worker, unsigned i, const auto& stop) {
                Trial trial;
                Q seed, alternative;
                double pos_m = 0, angle_rad = 0;
                if (!solveAlternativePose(worker,left,start,target,i,seed,alternative,pos_m,angle_rad,requested)) {
                    trial.route.reason = "alternate IK rejected";
                    return trial;
                }
                const auto arm = armOf(worker, alternative);
                trial.log["ik_seed_arm_rad"] = array(seed);
                trial.log["endpoint_position_error_m"] = pos_m;
                trial.log["endpoint_angle_error_rad"] = angle_rad;
                trial.route = directRoute(worker,left,start,arm,stop);
                if (!trial.route.ok && !stop()) {
                    trial.route = detourRoute(worker,left,start,arm,i,stop);
                }
                return trial;
            });
    }
    report["elapsed_ms"] = std::chrono::duration<double,std::milli>(Clock::now()-started).count();
    return winner;
}
} // namespace

int main(int argc, char** argv) try {
    require(argc == 3 || argc == 4, "usage: self_collision_probe REPO EMPTY_OUTPUT_DIR [WORKERS]");
    const fs::path root = fs::canonical(argv[1]);
    const fs::path out = argv[2];
    fs::create_directories(out);
    require(fs::is_empty(out), "output must be an empty directory");
    const int workers = argc == 4 ? std::stoi(argv[3]) : 4;
    require(workers >= 1 && workers <= 8, "workers must be between 1 and 8");
    const fs::path robot_share = ament_index_cpp::get_package_share_directory("onecube_robot_description");
    const fs::path motion_share = ament_index_cpp::get_package_share_directory("motion_control_pkg");
    const fs::path description = robot_share / "urdf/onecube_robot_description.urdf";
    const fs::path sdk_config = motion_share / "config/ccs_m6_40.MvKDCfg";
    loadRouteLimits(sdk_config.string());
    rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
    Models models;
    for (int i=0; i<workers; ++i) {
        models.push_back(std::make_unique<MiracleMAlgo>(description.string(),robot_share.parent_path().string()));
        configureRouteModel(*models.back());
    }
    auto& model = *models.front();
    auto scene = IkRecoveryAccess::scene(model);
    scene["urdf_path"] = description.string();
    scene["sdk_config_path"] = sdk_config.string();
    scene["sdk_position_limits"] = IkRecoveryAccess::sdkArmPositionLimits(model);
    writeJson(out/"scene.json", scene);
    const auto reference = referenceState(root);
    Q start, goal_arm, goal;
    require(findCrossingFixture(model,left,reference,start,goal_arm), "no crossing fixture");
    require(model.mergeSingleArmJoints(left,start,goal_arm,goal), "bad joint target");
    std::vector<unsigned> fixed_seeds(48);
    std::iota(fixed_seeds.begin(), fixed_seeds.end(), 0U);
    Json::Value fixed_report;
    const auto fixed = recover(models,start,goal,nullptr,fixed_report,fixed_seeds);
    require(fixed_report["target_valid"].asBool() && fixed_report["direct_result"] == "self_collision",
            "direct MoveJ must have legal endpoints and an interior collision");
    exportRoute(out,"movej_crossing",model.getModel(),fixed,fixed_report);

    Q colliding;
    Eigen::Isometry3d requested;
    require(findCollidingPoseGoal(model,left,reference,colliding,requested), "could not reproduce colliding primary IK");
    Json::Value rejected;
    const auto invalid_movej = recover(models,reference,colliding,nullptr,rejected,fixed_seeds);
    require(!invalid_movej.route.ok && !rejected["target_valid"].asBool() && !rejected.isMember("alternative_attempts"),
            "MoveJ must reject a colliding exact goal");

    Json::Value pose_report;
    const auto pose = recover(models,reference,colliding,&requested,pose_report,fixed_seeds);
    require(!pose_report["target_valid"].asBool(), "primary IK must collide");
    exportRoute(out,"movep_colliding_ik",model.getModel(),pose,pose_report);
    // A bounded replay uses two specific RRT seeds which find geometric paths
    // but fail the final retimed-command validation. Recompute both failures.
    Q retry_start, primary;
    Eigen::Isometry3d retry_target;
    require(buildRetryPoseFixture(model,reference,retry_start,primary,retry_target),
            "could not reproduce legal primary IK");
    Json::Value retry_report;
    const auto retry = recover(models,retry_start,primary,&retry_target,retry_report,{113,227});
    const auto& fixed_attempts = retry_report["fixed_attempts"];
    require(retry_report["target_valid"].asBool() && retry_report["direct_result"] == "self_collision" &&
            fixed_attempts.size()==2 && !fixed_attempts[0]["valid_route"].asBool() &&
            !fixed_attempts[1]["valid_route"].asBool() && retry_report["alternative_attempts"].size()>0,
            "expected failed fixed-goal attempts before switching IK");
    exportRoute(out,"movep_exhausted_routes",model.getModel(),retry,retry_report);
    std::cout << "All three recovery scenarios and the fixed-goal rejection passed" << std::endl;
    return 0;
} catch (const std::exception& e) {
    std::cerr << "Experiment failed: " << e.what() << '\n';
    return 1;
}
