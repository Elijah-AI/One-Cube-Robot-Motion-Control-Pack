#include "motion_control_pkg/motion/self_collision_recovery.hpp"
#include "motion_control_pkg/miracle_m_algo.hpp"
#include "motion_control_pkg/execution/control_period.hpp"
#include "motion_control_pkg/motion/ik_seed_sampler.hpp"
#include "motion_control_pkg/motion/ik_recovery_transport.hpp"
#include <ompl/datastructures/NearestNeighborsLinear.h>

namespace motion = motion_control_pkg::motion;
namespace ob = ompl::base;
namespace og = ompl::geometric;
using motion::SelfCollisionPlan;
namespace {
using Q = std::vector<double>;
using Path = std::vector<Q>;
using Stop = motion::IkStop;
constexpr double dt = motion_control_pkg::execution::kDualArmControlPeriodSeconds;

template<class Row> Json::Value numbers(const Row& row) {
    Json::Value out(Json::arrayValue);
    for (double x : row) out.append(x);
    return out;
}
Q values(const Json::Value& row) {
    Q q;
    for (const auto& x : row) q.push_back(x.asDouble());
    return q;
}
Json::Value matrix(const Eigen::Isometry3d& pose) {
    return numbers(Q(pose.matrix().data(), pose.matrix().data()+16));
}
Eigen::Isometry3d poseFrom(const Json::Value& row) {
    if (row.size()!=16) throw std::invalid_argument("invalid recovery transform");
    Eigen::Isometry3d pose;
    for (unsigned i=0; i<16; ++i) pose.matrix().data()[i]=row[i].asDouble();
    return pose;
}

double distance(const Q& a, const Q& b) {
    if (a.size()!=7 || b.size()!=7) return std::numeric_limits<double>::infinity();
    double d=0;
    for (unsigned i=0; i<7; ++i) {
        if (!std::isfinite(a[i]) || !std::isfinite(b[i])) return std::numeric_limits<double>::infinity();
        d=std::max(d,std::abs(a[i]-b[i]));
    }
    return d;
}
bool within(const Q& q, const SelfCollisionPlan& p) {
    if (q.size()!=7) return false;
    motion::JointVector joints;
    std::copy(q.begin(),q.end(),joints.begin());
    return motion::validateJointTarget(joints,p.position.lower,p.position.upper,p.wrists[p.left?0:1]).valid;
}
bool valid(MiracleMAlgo& algo, const SelfCollisionPlan& p, const Q& arm) {
    Q full;
    return within(arm,p) && algo.mergeSingleArmJoints(p.left,p.full_start,arm,full) &&
        algo.isFullQValid(algo.toEigenConfig(full));
}
bool matches(MiracleMAlgo& algo, const SelfCollisionPlan& p, const Q& arm, const std::string& frame) {
    if (!p.root_to_end) return arm==p.joint_goal;
    Q full;
    Eigen::Isometry3d end;
    if (!algo.mergeSingleArmJoints(p.left,p.full_start,arm,full) ||
        !algo.getFramePoseAtConfiguration(algo.getModel().frames.front().name,frame,full,end)) return false;
    const Eigen::Isometry3d actual=end*p.end_to_tcp, goal=(*p.root_to_end)*p.end_to_tcp;
    return (actual.translation()-goal.translation()).norm()<=1e-4 &&
        Eigen::Quaterniond(actual.rotation()).angularDistance(Eigen::Quaterniond(goal.rotation()))<=1e-4;
}

bool checkCommands(MiracleMAlgo& algo, const SelfCollisionPlan& p, const Path& path,
                   Path& commands, const Stop& stop, std::string& error) {
    if (stop() || commands.empty() || distance(commands.front(),path.front())>1e-9 ||
        distance(commands.back(),path.back())>1e-9) return false;
    commands.front()=path.front();
    commands.back()=path.back();
    if (!motion::validateCommandDerivatives(commands,dt,p.rates.velocity,p.rates.acceleration,p.rates.jerk,error)) return false;
    Q q(7);
    for (std::size_t i=0; i<commands.size(); ++i) {
        const Q& a=commands[i?i-1:0];
        const Q& b=commands[i];
        const int intervals=i?std::max(2,static_cast<int>(std::ceil(distance(a,b)/0.01))):1;
        for (int k=1; k<=intervals; ++k) {
            if (stop()) return false;
            for (unsigned j=0; j<7; ++j) q[j]=k==intervals?b[j]:a[j]+(b[j]-a[j])*k/intervals;
            if (!valid(algo,p,q)) {
                error="self-collision or joint constraint at command "+std::to_string(i);
                return false;
            }
        }
    }
    return !stop();
}

bool retime(MiracleMAlgo& algo, const SelfCollisionPlan& p, const Path& path,
            bool direct, Path& commands, const Stop& stop, std::string& error) {
    if (stop() || path.size()<2) return false;
    commands.clear();
    const Q zero(7,0.);
    const bool ok=direct ?
        algo.ruckigPlan(dt,p.rates.velocity,p.rates.acceleration,p.rates.jerk,path.front(),zero,zero,path.back(),commands) :
        algo.toppraPlan(path,dt,p.rates.velocity,p.rates.acceleration,commands,
            MiracleMAlgo::ToppraSolverMode::kStableCartesian,std::numeric_limits<double>::infinity(),p.rates.jerk);
    return ok && checkCommands(algo,p,path,commands,stop,error);
}

class LocalSampler : public ob::RealVectorStateSampler {
public:
    LocalSampler(const ob::StateSpace* space, unsigned seed) : RealVectorStateSampler(space) {rng_.setLocalSeed(seed);}
};
class LocalTree : public og::RRTConnect {
public:
    LocalTree(const ob::SpaceInformationPtr& si, unsigned seed) : RRTConnect(si) {
        rng_.setLocalSeed(seed);
        setNearestNeighbors<ompl::NearestNeighborsLinear>();
    }
};
Path detour(MiracleMAlgo& algo, const SelfCollisionPlan& p, const Q& start, const Q& goal,
            unsigned seed, const Stop& stop) {
    auto space=std::make_shared<ob::RealVectorStateSpace>(7);
    ob::RealVectorBounds bounds(7);
    bounds.low=p.position.lower;
    bounds.high=p.position.upper;
    space->setBounds(bounds);
    space->setStateSamplerAllocator([seed](const ob::StateSpace* s){return std::make_shared<LocalSampler>(s,seed);});
    og::SimpleSetup setup(space);
    auto arm=[](const ob::State* s) {
        const double* q=s->as<ob::RealVectorStateSpace::StateType>()->values;
        return Q(q,q+7);
    };
    setup.setStateValidityChecker([&](const ob::State* s){return !stop() && valid(algo,p,arm(s));});
    auto si=setup.getSpaceInformation();
    si->setStateValidityCheckingResolution(0.045/space->getMaximumExtent());
    auto planner=std::make_shared<LocalTree>(si,seed);
    planner->setRange(0.6);
    setup.setPlanner(planner);
    ob::ScopedState<> a(space), b(space);
    for (unsigned j=0; j<7; ++j) {a[j]=start[j]; b[j]=goal[j];}
    setup.setStartAndGoalStates(a,b);
    if (setup.solve(ob::PlannerTerminationCondition(stop))!=ob::PlannerStatus::EXACT_SOLUTION || stop()) return {};
    const auto& states=setup.getSolutionPath().getStates();
    if (states.size()<2 || distance(arm(states.back()),goal)>1e-9) return {};
    Path path{start};
    for (std::size_t i=0; i+1<states.size();) {
        std::size_t next=states.size()-1;
        while (next>i+1 && !stop() && !si->checkMotion(states[i],states[next])) --next;
        if (stop()) return {};
        path.push_back(arm(states[next]));
        i=next;
    }
    path.back()=goal;
    return path;
}

Json::Value encode(const SelfCollisionPlan& p, const std::string& frame) {
    Json::Value r;
    r["kind"]="self_collision";
    r["left_arm"]=p.left;
    r["start"]=numbers(p.full_start);
    r["goal"]=numbers(p.joint_goal);
    r["lower"]=numbers(p.position.lower);
    r["upper"]=numbers(p.position.upper);
    r["vel"]=numbers(p.rates.velocity);
    r["acc"]=numbers(p.rates.acceleration);
    r["jerk"]=numbers(p.rates.jerk);
    for (const auto& arm:p.wrists) {
        Json::Value wrist(Json::arrayValue);
        for (const auto& row:arm) wrist.append(numbers(row));
        r["wrists"].append(wrist);
    }
    if (p.root_to_end) r["target_end"]=matrix(*p.root_to_end);
    r["tcp"]=matrix(p.end_to_tcp);
    r["end_frame"]=frame;
    return r;
}
SelfCollisionPlan decode(const Json::Value& r) {
    SelfCollisionPlan p{r["left_arm"].asBool(),values(r["start"]),values(r["goal"]),
        {true,values(r["lower"]),values(r["upper"]),{}},
        {true,values(r["vel"]),values(r["acc"]),values(r["jerk"]),{}},{},std::nullopt,poseFrom(r["tcp"])};
    for (unsigned a=0; a<2; ++a) for (unsigned i=0; i<4; ++i)
        for (unsigned j=0; j<3; ++j) p.wrists[a][i][j]=r["wrists"][a][i][j].asDouble();
    if (!r["target_end"].isNull()) p.root_to_end=poseFrom(r["target_end"]);
    return p;
}
} // namespace

Json::Value motion::evaluateSelfCollision(MiracleMAlgo& algo, const Json::Value& r,
                                          const Json::Value& seed, const IkStop& stop) {
    Json::Value result;
    result["solved"]=false;
    const auto p=decode(r);
    Q start;
    if (r["scene"]["mode"].asInt()!=1 || stop() || !algo.extractSingleArmJoints(p.left,p.full_start,start)) return result;
    Q goal=p.joint_goal;
    const bool alternate=seed.isMember("arm_seed");
    if (alternate) {
        Q full;
        if (!p.root_to_end || !algo.mergeSingleArmJoints(p.left,p.full_start,values(seed["arm_seed"]),full) ||
            !algo.solveSingleArmCartesianIk(p.left,full,*p.root_to_end,goal) ||
            distance(goal,p.joint_goal)<0.001) return result;
    }
    if (stop() || !valid(algo,p,goal) || !matches(algo,p,goal,r["end_frame"].asString())) return result;
    Path path{start,goal}, checked;
    std::string error;
    const bool direct=alternate && retime(algo,p,path,true,checked,stop,error);
    if (!direct) {
        if (stop()) return result;
        path=detour(algo,p,start,goal,seed["route_seed"].asUInt(),stop);
        if (!retime(algo,p,path,false,checked,stop,error)) return result;
    }
    // Send compact waypoints. The controller independently retimes and checks
    // its exact command stream against the held live scene before submission.
    result["solved"]=!stop();
    result["q"]["direct"]=direct;
    for (const auto& q:path) result["q"]["path"].append(numbers(q));
    return result;
}

bool IkRecoveryAccess::enabled(const MiracleMAlgo& algo) {return bool(algo.ik_recovery_);}

bool IkRecoveryAccess::planSelfCollision(MiracleMAlgo& algo, const SelfCollisionPlan& p,
                                         Path& commands, std::string& message) {
    auto scene_lock=algo.lockCollisionScene();
    const auto stop=[&]{return motion::ikPlanningStopped() || (algo.ik_recovery_stop_ && algo.ik_recovery_stop_());};
    Q start, other;
    if (algo.collision_check_mode_!=1 || !p.position.valid || !p.rates.valid || stop() ||
        !algo.extractSingleArmJoints(p.left,p.full_start,start) || !valid(algo,p,start) ||
        !algo.extractSingleArmJoints(!p.left,p.full_start,other) || other.size()!=7) {
        message="invalid self-collision planning start or stopped"; return false;
    }
    motion::JointVector frozen;
    std::copy(other.begin(),other.end(),frozen.begin());
    if (!motion::passesCcsJoint67Constraint(frozen,p.wrists[p.left?1:0])) {
        message="inactive arm violates its CCS wrist limits"; return false;
    }
    const auto frame=algo.model_.frames[p.left?algo.left_ee_frame_id_:algo.right_ee_frame_id_].name;
    const bool fixed=valid(algo,p,p.joint_goal) && matches(algo,p,p.joint_goal,frame);
    if (fixed) {
        Path primary{start,p.joint_goal};
        const bool ok=commands.empty()?retime(algo,p,primary,true,commands,stop,message):
            checkCommands(algo,p,primary,commands,stop,message);
        if (ok) {message="Ruckig"; return true;}
    }
    commands.clear();
    if (!fixed && !p.root_to_end) {message="fixed MoveJ endpoint violates self-collision or joint limits"; return false;}
    if (!algo.ik_recovery_ || stop()) {message="recovery pool unavailable or planning stopped"; return false;}
    try {
        Json::Value request=encode(p,frame);
        request["scene"]=scene(algo);
        const auto& options=algo.ik_recovery_->options();
        const auto end=motion::ik_transport::after(options.request_timeout_s);
        const auto remaining=[&]{return std::chrono::duration<double>(end-motion::IkClock::now()).count();};
        auto run=[&](bool alt, double budget) {
            if (budget<=0 || stop() || request["seeds"].empty()) return false;
            Json::Value chosen;
            request["remaining_s"]=budget;
            const auto accept=[&](const Json::Value& candidate) {
                const auto& path=candidate["path"];
                if (!path.isArray() || path.size()<2 || !candidate["direct"].isBool()) return false;
                const Q last=values(path[path.size()-1]);
                if (distance(values(path[0]),start)>1e-9 || !valid(algo,p,last) ||
                    !matches(algo,p,last,frame) || (!alt && last!=p.joint_goal)) return false;
                chosen=candidate;
                return true;
            };
            if (!algo.ik_recovery_->solve(request,accept,stop) || stop()) return false;
            Path path;
            for (const auto& row:chosen["path"]) {
                auto q=values(row);
                if (!within(q,p)) return false;
                path.push_back(std::move(q));
            }
            Path checked;
            if (!retime(algo,p,path,chosen["direct"].asBool(),checked,stop,message)) return false;
            commands.swap(checked);
            message=alt?"alternate IK":"fixed endpoint detour";
            RCLCPP_INFO(rclcpp::get_logger("MiracleMAlgo"),"Self-collision recovery: %s arm, %s, %zu commands, shared IK worker pool",
                        p.left?"left":"right",message.c_str(),commands.size());
            return true;
        };
        if (fixed) {
            const auto count=std::min<std::size_t>(options.seeds,8);
            for (unsigned i=0; i<count; ++i) {
                Json::Value job;
                job["route_seed"]=i;
                request["seeds"].append(job);
            }
            if (run(false,remaining()*(p.root_to_end?0.5:1.0))) return true;
        }
        if (p.root_to_end && remaining()>0 && !stop()) {
            namespace seeds=motion::ik_seeds;
            seeds::Request sample;
            sample.lower=p.position.lower; sample.upper=p.position.upper;
            sample.active={0,1,2,3,4,5,6};
            // CCS polynomial tables from the action govern wrist feasibility.
            auto generate=[&](const Q& reference) {
                sample.reference=reference;
                return seeds::generate(sample,options.seeds,{},[&](const Q& q){return within(q,p);},
                    [&]{return stop() || remaining()<=0;}).seeds;
            };
            auto from_start=generate(start);
            auto from_goal=within(p.joint_goal,p)?generate(p.joint_goal):std::vector<seeds::Seed>{};
            request["seeds"]=Json::Value(Json::arrayValue);
            for (std::size_t i=0; i<std::max(from_start.size(),from_goal.size()); ++i) {
                for (const auto* group:{&from_goal,&from_start}) {
                    if (i>=group->size() || request["seeds"].size()>=options.seeds) continue;
                    Json::Value job;
                    job["route_seed"]=request["seeds"].size();
                    job["arm_seed"]=numbers((*group)[i].q);
                    request["seeds"].append(job);
                }
            }
            if (run(true,remaining())) return true;
        }
        message="self-collision recovery exhausted or timed out";
    } catch(const std::exception& e) {message=e.what();}
    return false;
}
