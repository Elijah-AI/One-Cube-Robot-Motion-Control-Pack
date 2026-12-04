#include "motion_control_pkg/execution/latest_progress.hpp"
#include "motion_control_pkg/execution/enable_stationary_velocity.hpp"
#include "motion_control_pkg/execution/precision_parameters.hpp"
#include "motion_control_pkg/motion/precision_approach.hpp"
#include "motion_control_pkg/execution/motion_safety.hpp"
#include "motion_control_pkg/execution/ethercat_trajectory.hpp"
#include <type_traits>
#include "motion_control_pkg/motion/scoped_collision_scene.hpp"
/*
#####################################################################################
#
# Copyright (c) 2024 Miracle, Inc. All Rights Reserved.
#
# This software contains confidential and proprietary information of Miracle, Inc.
# ("Confidential Information"). You shall not disclose such Confidential Information
# and shall use it only in accordance with the terms of the license agreement you
# entered into with Miracle, Inc.
#
# UNAUTHORIZED COPYING, USE, OR DISTRIBUTION OF THIS SOFTWARE, OR ANY PORTION OR
# DERIVATIVE THEREOF, IS STRICTLY PROHIBITED. IF YOU HAVE RECEIVED THIS SOFTWARE IN
# ERROR, PLEASE NOTIFY GALBOT, INC. IMMEDIATELY AND DELETE IT FROM YOUR SYSTEM.
#
#####################################################################################
#
# Description: Miracle LowerBodyModule src file
# Version: 1.0
# Date:
# Author: 
# Note: This library is for Miracle driver package only.
#
#####################################################################################
#
# Revision History:
#
# Date       Version  Author       Description
# 2025-8-8   1.0.0    lv
# ---------- -------- ------------ -----------------------------------------------
#
#
*/

#include <mutex>
#include <sched.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>

#include "miracle_lower_body_module.hpp"
#include "motion_control_pkg/execution/preplanned_dispatch.hpp"
#include <algorithm>

// using json = Json;
using namespace miracle;

#define LEG_JOINT_LIMIT_ADJUST_RAD JOINT_LIMIT_ADJUST_RAD
#define LEG_JOINT_MAX_OVER_RAD JOINT_MAX_OVER_RAD

/* accelebraion time max */
#define TRAJECTORY_BUFF_MAX_MS 100
#define TRAJECTORY_LOCK_CPU_NO 0


namespace miracle {
    extern std::string robot_serial_no;
    // static std::mutex sys_mutex;
    // static std::mutex leg_mutex;

    // void *lowerbodyFollowTrajectoryThreadHandle(void *ptr) {

    //     MiracleLowerBodyModule *body_module = (MiracleLowerBodyModule *)ptr;
    //     body_module->followTrajectoryHandle();
    //     pthread_exit(0);
    //     return NULL;
    // }

    MiracleLowerBodyModule::MiracleLowerBodyModule(const char *module_name, const rclcpp::Node::SharedPtr node) : 
                            MiracleModule(module_name, node) {
        auto node_ptr = lockNode(__func__);
        if (!node_ptr) {
            return;
        }
        precision_policy_ = motion_control_pkg::execution::precisionParameters(*node_ptr, "leg_precision");
        // function init
        // m_function_map["get_follow_trajectory_status"] = std::bind(&MiracleLowerBodyModule::_getFollowTrajectoryState, this, std::placeholders::_1);
        // m_function_map["follow_trajectory"] = std::bind(&MiracleLowerBodyModule::__setFollowTrajectory, this, std::placeholders::_1);
        // m_function_map["stop_follow_trajectory"] = std::bind(&MiracleLowerBodyModule::_stopFollowTrajectory, this, std::placeholders::_1);
        // m_function_map["get_leg_joint_angles"] = std::bind(&MiracleLowerBodyModule::_getJointAngles, this, std::placeholders::_1);
        // m_function_map["set_leg_joint_angles"] = std::bind(&MiracleLowerBodyModule::__setJointAngles, this, std::placeholders::_1);
        // m_function_map["set_pose"] = std::bind(&MiracleLowerBodyModule::_setPose, this, std::placeholders::_1);


        // data init
        m_module_status.resize(LOWER_BODY_STATUS_MAX);
        m_module_enabled.resize(LEG_JOINTNUM);
        m_joints_min_pos.resize(LEG_JOINTNUM);
        m_joints_max_pos.resize(LEG_JOINTNUM);
        m_joints_cur_pos.resize(LEG_JOINTNUM);
        m_joints_cur_speed.resize(LEG_JOINTNUM);
        m_joints_cur_current.resize(LEG_JOINTNUM);
        m_traj_buffer_pos.resize(LEG_JOINTNUM);
        has_logged_error.resize(LEG_JOINTNUM);

        for (int i = 0; i < LEG_JOINTNUM; i++) {
            m_module_status[i] = 0;
            m_module_enabled[i] = 0;
            m_joints_cur_pos[i] = 0.0;
            m_joints_cur_speed[i] = 0.0;
            m_joints_cur_current[i] = 0.0;
            has_logged_error[i] = false;
        }
    
        m_jointID = {LEG_JOINT1, LEG_JOINT2, LEG_JOINT3, BODY_JOINT};

        // node_ptr->declare_parameter("leg_chain_start", std::string());
        // node_ptr->declare_parameter("leg_chain_end", std::string());
        node_ptr->declare_parameter("leg_joint_zero", std::vector<int>{0, 0, 0, 0});
        node_ptr->declare_parameter("leg_joint_dir", std::vector<int>{1, 1, 1, 1});
        body_orientation_tracking_tolerance_rad_ = node_ptr->declare_parameter(
            "leg_body_orientation_tracking_tolerance_rad", 0.02);
        if (!std::isfinite(body_orientation_tracking_tolerance_rad_) ||
            body_orientation_tracking_tolerance_rad_ <= 0.0 ||
            body_orientation_tracking_tolerance_rad_ > 0.1) {
            throw std::invalid_argument("leg_body_orientation_tracking_tolerance_rad must be in (0, 0.1]");
        }


        // node_ptr->get_parameter("leg_chain_start", m_chain_start);
        // node_ptr->get_parameter("leg_chain_end", m_chain_end);
        
        std::vector<long int> temp_joint_zero, temp_joint_dir;

        if(node_ptr->get_parameter("leg_joint_zero", temp_joint_zero)) {
            RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"Got leg joint zero: %ld, %ld, %ld, %ld", temp_joint_zero[0], temp_joint_zero[1], 
                        temp_joint_zero[2], temp_joint_zero[3]);
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"Failed to get parameter leg joint zero");
        }

        if(node_ptr->get_parameter("leg_joint_dir", temp_joint_dir)) {
            RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"Got leg joint dir: %ld, %ld, %ld, %ld", temp_joint_dir[0], temp_joint_dir[1], 
                        temp_joint_dir[2], temp_joint_dir[3]);
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"Failed to get parameter leg joint dir");
        }

        m_joint_zero.clear();
        m_joint_dir.clear();
        for (long int value : temp_joint_zero) {
            m_joint_zero.push_back(static_cast<int32_t>(value));
        }
        
        for (long int value : temp_joint_dir) {
            m_joint_dir.push_back(static_cast<int8_t>(value));
        }

        joint_state_pub_ = node_ptr->create_publisher<sensor_msgs::msg::JointState>("/leg_joint_states", 10);
        joint_state_msg_.name = {"leg_joint1", "leg_joint2", "leg_joint3", "body_joint"};
        joint_state_msg_.position.resize(LEG_JOINTNUM, 0.0);
        joint_state_msg_.velocity.resize(LEG_JOINTNUM, 0.0);
        joint_state_msg_.effort.resize(LEG_JOINTNUM, 0.0);

        // m_cloud_collision_run_stop = false;
        is_executing_leg_.store(false);
    }

    MiracleLowerBodyModule::~MiracleLowerBodyModule() {
        deinitDevices();

        m_recv_thread_stop = true;
        if (m_ethercat_recv_handler && m_ethercat_recv_handler->joinable()) {
            m_ethercat_recv_handler->join();
        }

        if (execution_thread_move_pose_.joinable()) {
            execution_thread_move_pose_.join();
        }
        if (execution_thread_move_joints_.joinable()) {
            execution_thread_move_joints_.join();
        }

        RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s -%s Deconstruct successed", m_module_name, __func__);
    }
    /*
    ** init status msg basic info
    */
    // void MiracleLowerBodyModule::initStatusMsg(robot_msg::msg::MiracleModuleStatus &status_msg) {
    //     status_msg.name.resize(LOWER_BODY_STATUS_MAX);
    //     status_msg.status.resize(LOWER_BODY_STATUS_MAX);
    //     for (int i = 0; i < LEG_JOINTNUM; i++) {
    //         status_msg.name[i] = "joint" + std::to_string(i+1);
    //     }
    //     status_msg.name[LOWER_BODY_STATUS_WORK_STATE] = "work_state";
    //     // TODO:add other state handle
    // }

    void MiracleLowerBodyModule::initGmcaModule(std::shared_ptr<MiracleMAlgo> &miracleAlgo) {
        m_galgo = miracleAlgo;
        m_galgo->getChainJointsLimt(4, m_joints_min_pos, m_joints_max_pos);
        RCLCPP_INFO(rclcpp::get_logger("Lower body module"),"%s m_joints_min_pos:[%f,%f,%f,%f] m_joints_max_pos:[%f,%f,%f,%f]", m_module_name, m_joints_min_pos[0], m_joints_min_pos[1],
                m_joints_min_pos[2], m_joints_min_pos[3], m_joints_max_pos[0], m_joints_max_pos[1], m_joints_max_pos[2], m_joints_max_pos[3]);

    }

    void MiracleLowerBodyModule::initDevices(std::shared_ptr<EthercatBusManager> &bus_manager) {
        RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s +%s", m_module_name, __func__);
        // int len = strlen(com_name);
        // memcpy(m_bus_name, com_name, len > sizeof(m_bus_name) ? sizeof(m_bus_name) : len);

        m_inited = true;
        
        // m_power_manager = power_manager;
        m_bus_manager = bus_manager;

        recvDataThread();

        RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s -%s", m_module_name, __func__);
    }


    void MiracleLowerBodyModule::deinitDevices(void) {

        m_inited = false;

        RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s -%s", m_module_name, __func__);
    }

    
    void MiracleLowerBodyModule::recvDataThread() {
        if (m_ethercat_recv_handler && m_ethercat_recv_handler->joinable()) {
            m_ethercat_recv_handler->join();
        }
        m_ethercat_recv_handler = std::make_shared<std::thread>(std::bind(&MiracleLowerBodyModule::lowerBodyRevCallBack, this));

    }

    void MiracleLowerBodyModule::publishJointState() {
        if (!joint_state_pub_) {
            return;
        }

        auto node_ptr = lockNode(__func__);
        if (!node_ptr) {
            return;
        }

        motion_control_pkg::execution::JointCompletionFeedback measured;
        std::string error;
        if (!motion_control_pkg::execution::readEthercatChainFeedback(m_bus_manager,m_jointID,measured,error))return;
        const auto age=std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now()-measured.acquired).count();
        joint_state_msg_.header.stamp = node_ptr->now()-rclcpp::Duration::from_nanoseconds(age);
        joint_state_msg_.position = measured.position;
        joint_state_msg_.velocity = measured.velocity;
        joint_state_msg_.effort.clear();
        joint_state_pub_->publish(joint_state_msg_);
    }

    void MiracleLowerBodyModule::lowerBodyRevCallBack() {

        int loop_cnt = 0, loop_cnt2 = 0;
        while(!m_recv_thread_stop) {

            if (!getJointPosAndVel(m_joints_cur_pos, m_joints_cur_speed, m_joints_cur_current, m_module_status)) { usleep(TRAJ_CYCLE_US); continue; }
            // m_module_status[LOWER_BODY_STATUS_WORK_STATE] = 0;
    
    
            // RCLCPP_INFO(rclcpp::get_logger("Lower body module"),"%s angle: %f:%f:%f:%f", m_module_name, m_joints_cur_pos[0], m_joints_cur_pos[1], m_joints_cur_pos[2],
            //         m_joints_cur_pos[3]);
            if (m_galgo) {
                m_galgo->updateChainJointsAngle(m_gmca_chain_name, m_joints_cur_pos);
              //  m_galgo->updateChainJointsVelocity(m_gmca_chain_name, m_joints_cur_speed);
            }
            
            //48ms周期
            if(loop_cnt == 0) {
                publishJointState();
            }

            //500ms周期
            if(loop_cnt2 == 0) {
                
                if (m_module_status_cb) {
                    m_module_status_cb(m_module_status);
                }

            }

            loop_cnt++;
            loop_cnt = loop_cnt%12;
            loop_cnt2++;
            loop_cnt2 = loop_cnt2%125;
            usleep(TRAJ_CYCLE_US);
        }

    }

    bool MiracleLowerBodyModule::getJointPosAndVel(std::vector<double> &actu_pos, std::vector<double> &actu_vel, std::vector<double> &actu_curr, std::vector<uint64_t> &error_code) {
        
        std::vector<DriverSDK::motorActualStruct> status_data;
        std::chrono::steady_clock::time_point acquired;
        std::uint64_t sequence=0;
        if (!m_bus_manager || !m_bus_manager->getTimedMotorActualSnapshot(status_data,acquired,sequence) ||
            sequence==0 || acquired>std::chrono::steady_clock::now() ||
            std::chrono::steady_clock::now()-acquired>=std::chrono::milliseconds(100)) {
            static rclcpp::Clock feedback_log_clock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("lower_body_module"),feedback_log_clock,2000,
                "%s: timestamped EtherCAT feedback unavailable or stale",m_module_name);
            return false;
        }

        for (auto id:m_jointID) {
            if (id>=status_data.size())return false;
            const auto& m=status_data[id];
            if (!std::isfinite(m.pos)||!std::isfinite(m.vel)||
                !motion_control_pkg::sdk::ethercatFeedbackValid(m))return false;
        }
        try {
            for(size_t i = 0; i < actu_pos.size(); i++) {

                // int32_t cur_pos = status_data.at(m_jointID[i]).actualPosition;
                // int32_t cur_vel = status_data.at(m_jointID[i]).actualVelocity;
                
                // double rad_pos = m_joint_dir[i] * (cur_pos-m_joint_zero[i]) * (2*M_PI) / m_cnt_per_cycle;
                // double rad_vel = m_joint_dir[i] * cur_vel * (2*M_PI) / m_cnt_per_cycle;

                // actu_pos[i] = rad_pos;
                // actu_vel[i] = rad_vel;            
                actu_pos[i] = status_data[m_jointID[i]].pos;
                actu_vel[i] = status_data[m_jointID[i]].vel;
                actu_curr[i] = status_data[m_jointID[i]].tor;
                
                error_code[i] = status_data[m_jointID[i]].errorCode;
                m_module_enabled[i] = status_data[m_jointID[i]].statusWord;
            }
        }
        catch (const std::exception &e) {
            RCLCPP_ERROR(rclcpp::get_logger("leg_module"),"%s %s get motor data error %s", m_module_name, __func__, e.what());
            return false;
        }

        
        return true;
    }

    
    bool MiracleLowerBodyModule::setMulJointPos(const std::vector<double> pos, std::vector<uint16_t> ethcat_id) {

        if(pos.size() != ethcat_id.size()) {
            RCLCPP_ERROR(rclcpp::get_logger("leg_module"),
                         "%s %s rejected: positions=%zu motor_ids=%zu",
                         m_module_name, __func__, pos.size(), ethcat_id.size());
            return false;
        }
        std::vector<DriverSDK::motorTargetStruct> motor_target_data(pos.size());
        for (size_t i = 0; i < pos.size(); i++) {
            motor_target_data[i].pos = static_cast<float>(pos[i]);
            motor_target_data[i].vel = 0.0f;
            motor_target_data[i].tor = 0.0f;
            motor_target_data[i].kp = 0.0f;
            motor_target_data[i].kd = 0.0f;
            motor_target_data[i].enabled = 1;
        }
        if (!m_bus_manager || !m_bus_manager->updateMotorTargets(ethcat_id, motor_target_data)) {
            RCLCPP_ERROR(rclcpp::get_logger("leg_module"),
                         "%s %s updateMotorTargets failed: bus_present=%d trajectory_index=%d motors=%zu",
                         m_module_name, __func__, static_cast<bool>(m_bus_manager),
                         static_cast<int>(m_traj_point_index), ethcat_id.size());
            for (size_t i = 0; i < ethcat_id.size(); ++i) {
                RCLCPP_ERROR(rclcpp::get_logger("leg_module"),
                             "Rejected leg target: joint_index=%zu motor_id=%u alias=%u position_rad=%.9f",
                             i, static_cast<unsigned int>(ethcat_id[i]),
                             static_cast<unsigned int>(ethcat_id[i] + 1), pos[i]);
            }
            return false;
        }
        
        return true;
    }

    /*
    ** set bms data callback for upper
    // */
    // void MiracleLowerBodyModule::setBmsDataCB(miracleBmsCB cb) {
    //     m_bms_cb = cb;
    // }

    /*
    ** if leg is moving, then this will return true
    **/
    bool MiracleLowerBodyModule::isMoving(void) {
        return m_traj_run;
    }

    //此模板函数要不同 Action 文件（.action）中，下面用到的字段名称必须一模一样
    template <typename ActionT>
    void MiracleLowerBodyModule::followTrajectoryHandle(
        std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle,
        const std::chrono::steady_clock::time_point& action_started_at,
        double ik_time_seconds, double planning_time_seconds) {
        using namespace motion_control_pkg::execution;
        auto result = std::make_shared<typename ActionT::Result>();
        MotionSafetyScope safety_scope(4U);
        auto feedback = std::make_shared<typename ActionT::Feedback>();
        const auto goal = goal_handle->get_goal();
        const auto action_precision = motion_control_pkg::execution::actionPrecisionPolicy(
            precision_policy_, goal->precision_arrival);
        const auto started = JointCompletionGuard::Clock::now();
        const auto deadline = action_started_at + std::chrono::milliseconds(goal->timeout_ms);
        const auto check = [&](std::string& error) {
            if (goal_handle->is_canceling()) { error = "leg trajectory canceled"; return false; }
            if (!rclcpp::ok()) { error = "ROS shutdown during leg trajectory"; return false; }
            if (goal->timeout_ms <= 0 || JointCompletionGuard::Clock::now() >= deadline) {
                error = "leg trajectory timeout"; return false;
            }
            return true;
        };
        const auto publish = [&](float progress) {
            feedback->progress_rate = progress;
            feedback->dual_task_status = progress < 95 ? ActionT::Feedback::STATUS_EXECUTING :
                ActionT::Feedback::STATUS_WAITING_FOR_COMPLETION;
            feedback->task_status = progress < 95 ? "executing" : "waiting for measured settling";
            feedback->current_step_info = feedback->task_status;
            if (auto node = lockNode(__func__)) feedback->header.stamp = node->now();
            goal_handle->publish_feedback(feedback);
        };
        {
            LatestProgressPublisher progress(publish);
            const auto progress_check = [&](std::string& error) {
                if (!check(error)) return false;
                if (progress.failed()) {error=progress.error();return false;}
                return true;
            };
            try {
                result->success = executeEthercatTrajectory(m_traj_pos, m_bus_manager, m_jointID,
                    [&](const std::vector<double>& q) { return setMulJointPos(q, m_jointID); },
                    progress_check, [&](float value){progress.update(value);}, deadline, result->final_distance_error, result->error_message, action_precision,
                    std::is_same_v<ActionT, MoveJoints> ? precision_gate_ : motion_control_pkg::motion::kNoApproachGate);
            } catch (const std::exception& e) {
                result->error_message=e.what();
                safety_scope.finish(false,result->error_message);
                progress.stop();throw std::runtime_error(result->error_message);
            } catch (...) {
                result->error_message="unknown precision trajectory execution exception";
                safety_scope.finish(false,result->error_message);
                progress.stop();throw std::runtime_error(result->error_message);
            }
            // Fence/confirm a failed motion before waiting for observer I/O.
            if (!result->success) safety_scope.finish(false,result->error_message);
            progress.stop();
            if (progress.failed() && result->success) {
                result->success=false;result->error_message=progress.error();
            }
        }
        if constexpr (std::is_same_v<ActionT, MovePose>) {
            if (result->success) {
                JointCompletionFeedback measured;
                std::vector<double> full;
                Eigen::Isometry3d actual;
                if (!readEthercatChainFeedback(m_bus_manager, m_jointID, measured, result->error_message) ||
                    !m_galgo->getFullJointState(full)) {
                    result->success = false;
                    result->error_message = "cannot read final measured leg pose";
                } else {
                    const std::array<const char*, 4> names{{"leg_joint1", "leg_joint2", "leg_joint3", "body_joint"}};
                    const auto& model = m_galgo->getModel();
                    for (std::size_t j = 0; j < names.size(); ++j)
                        full.at(model.joints[model.getJointId(names[j])].idx_q()) = measured.position.at(j);
                    const auto& pose = goal->target_pose.pose;
                    Eigen::Quaterniond target(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
                    if (!m_galgo->getFramePoseAtConfiguration("base_link", "body_link", full, actual) ||
                        !actual.matrix().allFinite() || !target.coeffs().allFinite() || target.norm() < 1e-8) {
                        result->success = false;
                        result->error_message = "invalid final leg FK or target";
                    } else {
                        result->final_distance_error = (actual.translation() -
                            Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z)).norm();
                        const double angle = Eigen::Quaterniond(actual.rotation()).angularDistance(target.normalized());
                        if (!std::isfinite(result->final_distance_error) || !std::isfinite(angle) ||
                            result->final_distance_error > kGoalTranslationToleranceM || angle > kGoalRotationToleranceRad) {
                            result->success = false;
                            result->error_message = "leg MovePose exceeds 3 mm / 0.02 rad target tolerance";
                        }
                    }
                }
            }
        }
        result->execution_time = std::chrono::duration<double>(JointCompletionGuard::Clock::now() - action_started_at).count();
        result->timing_breakdown_valid = true;
        result->ik_time = std::max(0.0, ik_time_seconds);
        result->planning_time = std::max(0.0, planning_time_seconds);
        result->motion_time = std::chrono::duration<double>(JointCompletionGuard::Clock::now() - started).count();
        result->success = safety_scope.finish(result->success && !goal_handle->is_canceling(), result->error_message);
        if (goal_handle->is_canceling()) goal_handle->canceled(result);
        else if (result->success) { publish(100.0F); goal_handle->succeed(result); }
        else goal_handle->abort(result);
        is_executing_leg_.store(false);
    }

    // bool MiracleLowerBodyModule::isRunMode(CallbackResult &r) {
    //     if (!m_inited || !m_bus_manager) { // || isError()) {  //TODO 待修改
    //         r.status_code = 20506;
    //         r.message = "腿关节模块未初始化";
    //         return false;
    //     }
    //     return true;
    // }

    bool MiracleLowerBodyModule::isMotorError(){
        for(int i = 0; i < LEG_JOINTNUM; i++) {
            if(m_module_status[i]) {
                return true;
            }
        }
        return false;

    }

    bool MiracleLowerBodyModule::checkJointsAngleOk(std::vector<double> angles) {

        for(int i = 0; i < LEG_JOINTNUM; i++) {
            if((angles[i] >= m_joints_min_pos[i]) && (angles[i] <= m_joints_max_pos[i])) {
                continue;
            } else {
                return false;
            }
        }
        return true; 
    }

    bool MiracleLowerBodyModule::is_idle(int module_id) const
    {
        if(module_id == ID_LEG)
        {
            return !is_executing_leg_.load();
        }
        else
        {
            return false;
        }
    }

    void MiracleLowerBodyModule::start_execution_move_joints(std::shared_ptr<GoalHandleMoveJoints> goal_handle)
    {
        bool expected = false;
        if (!is_executing_leg_.compare_exchange_strong(expected, true)) {
            auto result = std::make_shared<MoveJoints::Result>();
            result->success = false;
            result->error_message = "leg is already occupied by another task";
            goal_handle->abort(result);
            return;
        }
        try {
            if (execution_thread_move_joints_.joinable()) {
                execution_thread_move_joints_.join();
            }
            execution_thread_move_joints_ = std::thread(
                &MiracleLowerBodyModule::execution_loop_move_joints, this, goal_handle);
        } catch (const std::exception& error) {
            is_executing_leg_.store(false);
            auto result = std::make_shared<MoveJoints::Result>();
            result->success = false;
            result->error_message = error.what();
            goal_handle->abort(result);
        }
    }


    void MiracleLowerBodyModule::start_execution_move_pose(std::shared_ptr<GoalHandleMovePose> goal_handle)
    {
        bool expected = false;
        if (!is_executing_leg_.compare_exchange_strong(expected, true)) {
            auto result = std::make_shared<MovePose::Result>();
            result->success = false;
            result->error_message = "leg is already occupied by another task";
            goal_handle->abort(result);
            return;
        }
        try {
            if (execution_thread_move_pose_.joinable()) {
                execution_thread_move_pose_.join();
            }
            execution_thread_move_pose_ = std::thread(
                &MiracleLowerBodyModule::execution_loop_move_pose, this, goal_handle);
        } catch (const std::exception& error) {
            is_executing_leg_.store(false);
            auto result = std::make_shared<MovePose::Result>();
            result->success = false;
            result->error_message = error.what();
            goal_handle->abort(result);
        }
    }

    bool MiracleLowerBodyModule::prepare_preplanned_dispatch(
        const std::vector<std::vector<double>>& positions,
        std::string& error_message)
    {
        prepared_dispatch_valid_ = false;
        if (positions.empty()) {
            error_message = "preplanned leg trajectory is empty";
            return false;
        }
        for (const auto& point : positions) {
            if (point.size() != LEG_JOINTNUM ||
                !std::all_of(point.begin(), point.end(), [](double value) {
                    return std::isfinite(value);
                }))
            {
                error_message = "preplanned leg trajectory must contain four finite joints";
                return false;
            }
        }
        for (const auto& point : positions) {
            if (!checkJointsAngleOk(point)) {
                error_message = "preplanned leg trajectory violates joint limits";
                return false;
            }
        }
        if (!m_bus_manager || !m_bus_manager->enableMotors(m_jointID)) {
            error_message = "leg motor enable safety check failed";
            return false;
        }
        prepared_positions_ = positions;
        prepared_dispatch_valid_ = true;
        error_message.clear();
        return true;
    }

    bool MiracleLowerBodyModule::dispatch_preplanned(
        const std::vector<std::vector<double>>& positions,
        const std::chrono::steady_clock::time_point& start_time,
        const std::shared_ptr<motion_control_pkg::execution::CancellationToken>& cancel,
        std::string& error_message)
    {
        if (!prepared_dispatch_valid_ || positions != prepared_positions_) {
            error_message = "leg dispatch requires the successfully prepared trajectory";
            if (cancel) cancel->request();
            return false;
        }
        prepared_dispatch_valid_ = false;
        if (cancel && cancel->requested()) {
            error_message = "preplanned leg trajectory canceled before execution";
            return false;
        }
        m_traj_run = true;
        const bool success = motion_control_pkg::execution::dispatchPreplannedSamples(
            positions.size(), start_time, cancel, [&](std::size_t index) {
            m_traj_buffer_pos = positions[index];
            if (index + 1U == positions.size()) {
                RCLCPP_INFO(
                    rclcpp::get_logger("leg_module"),
                    "%s preplanned command %zu/%zu: joint1=%.9f, joint2=%.9f, "
                    "joint3=%.9f, body_joint=%.9f",
                    m_module_name, index + 1U, positions.size(),
                    m_traj_buffer_pos[0], m_traj_buffer_pos[1],
                    m_traj_buffer_pos[2], m_traj_buffer_pos[3]);
            }
            if (!setMulJointPos(m_traj_buffer_pos, m_jointID)) {
                error_message = "leg motor command rejected";
                m_traj_run = false;
                return false;
            }
            return true;
        }, error_message);
        m_traj_run = false;
        return success;
    }

    bool MiracleLowerBodyModule::execute_preplanned_trajectory(
        const std::vector<std::vector<double>>& positions,
        const std::chrono::steady_clock::time_point& start_time,
        const std::shared_ptr<motion_control_pkg::execution::CancellationToken>& cancel,
        std::string& error_message)
    {
        if (cancel && cancel->requested()) {
            error_message = "preplanned leg trajectory canceled before preparation";
            return false;
        }
        if (!prepare_preplanned_dispatch(positions, error_message)) {
            return false;
        }
        return dispatch_preplanned(positions, start_time, cancel, error_message);
    }

    bool MiracleLowerBodyModule::reserve_preplanned_trajectory_resource(
        std::string& error_message)
    {
        bool expected = false;
        if (!is_executing_leg_.compare_exchange_strong(expected, true)) {
            error_message = "leg is already occupied by another task";
            return false;
        }
        error_message.clear();
        return true;
    }

    void MiracleLowerBodyModule::release_preplanned_trajectory_resource() noexcept
    {
        is_executing_leg_.store(false);
    }


    void MiracleLowerBodyModule::execution_loop_move_joints(std::shared_ptr<GoalHandleMoveJoints> goal_handle)
    {
        if (goal_handle->get_goal()->leg_motion_mode != MoveJoints::Goal::LEG_JOINT_TARGETS) {
            execution_loop_body_motion(goal_handle);
            return;
        }
        if (goal_handle->get_goal()->joint_name.size() == 2 ||
            goal_handle->get_goal()->position.size() == 2 ||
            goal_handle->get_goal()->joint_name.size() == 3 ||
            goal_handle->get_goal()->position.size() == 3) {
            execution_loop_body_orientation(goal_handle);
            return;
        }
        const auto action_started_at = std::chrono::steady_clock::now();
        const auto goal = goal_handle->get_goal();
        const auto action_precision = motion_control_pkg::execution::actionPrecisionPolicy(
            precision_policy_, goal->precision_arrival);
        auto feedback = std::make_shared<MoveJoints::Feedback>();
        auto result = std::make_shared<MoveJoints::Result>();

        // if (checkPowerState(result)) {
        //     return result;
        // }
        float motion_rate = goal->speed;
        std::vector<double> angles = goal->position;            //rad

        RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s %s MotionRate: %f", m_module_name, __func__, motion_rate);
        

        if (motion_rate > 1.0 || motion_rate < 0.0) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s %s motion_rate set error, need to set between (0.0, 1.0)", m_module_name, __func__);
            result->success = ACTION_FAIL;
            result->error_message = "speed out of range";
            goal_handle->abort(result);
            is_executing_leg_.store(false);  
            return ;
        }
        if(angles.size() != LEG_JOINTNUM) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s %s param error: joint_angles size is not match", m_module_name, __func__);
            result->success = ACTION_FAIL;
            result->error_message = "joint_angles size error";
            goal_handle->abort(result);
            is_executing_leg_.store(false);  
            return ;
        }

        if (!checkJointsAngleOk(angles)) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s %s param error: joint_angles out of range", m_module_name, __func__);
            result->success = ACTION_FAIL;
            result->error_message = "joint angles out of range";
            goal_handle->abort(result);
            is_executing_leg_.store(false);  
            return;
        }

        double plan_dt = 1.0 / TRAJ_FREQ;
        double max_velocity = 1.5 * motion_rate;
        double max_acc = 5 * motion_rate;
        double max_jerk = 10 * motion_rate;

        // current info
        std::vector<double> joint_cur_pos(LEG_JOINTNUM);
        std::vector<double> joint_cur_vel(LEG_JOINTNUM);
        std::vector<double> joint_cur_acc(LEG_JOINTNUM);

        for (int i = 0; i < LEG_JOINTNUM; i++) {
            joint_cur_pos[i] = m_joints_cur_pos[i];
            joint_cur_vel[i] = m_joints_cur_speed[i];
            joint_cur_acc[i] = 0.0;                    //...关节没有
        }
        m_traj_point_index = 0;
        RCLCPP_WARN(rclcpp::get_logger("lower_body_module"),"%s %s %d cur_vel:[%f,%f]", m_module_name, __func__, m_traj_point_index, joint_cur_vel[0], joint_cur_vel[1]);
        //     max_acc *= 1.5; 未停止直接重新规划时用
        //     max_jerk *= 1.5;
        // } else {
        if (!m_bus_manager || !m_bus_manager->enableMotors(m_jointID)) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),
                         "%s refused to start: motor enable safety check failed", m_module_name);
            result->success = ACTION_FAIL;
            result->error_message = "leg motor enable safety check failed";
            goal_handle->abort(result);
            is_executing_leg_.store(false);
            return;
        }
        for (int i = 0; i < LEG_JOINTNUM; i++) {
            joint_cur_pos[i] = m_joints_cur_pos[i];
            joint_cur_vel[i] = m_joints_cur_speed[i];
        }

        try {

            RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s %s %f from [%f,%f,%f,%f] to [%f,%f,%f,%f]", m_module_name, __func__, motion_rate, m_joints_cur_pos[0], m_joints_cur_pos[1], m_joints_cur_pos[2], m_joints_cur_pos[3],
                  angles[0], angles[1], angles[2], angles[3]);

            std::vector<std::vector<double>> traj_pos_new;
            std::vector<std::vector<double>> traj_vel_new;
            std::vector<std::vector<double>> traj_acc_new;

            const auto planning_started_at = std::chrono::steady_clock::now();
            motion_control_pkg::execution::JointCompletionFeedback measured;
            std::string measured_error;
            if (!motion_control_pkg::execution::readEthercatChainFeedback(m_bus_manager, m_jointID, measured, measured_error))
                throw std::runtime_error(measured_error);
            if (std::any_of(measured.velocity.begin(), measured.velocity.end(), [](double v) {
                    return std::abs(v) > motion_control_pkg::execution::kBodyStationaryVelocity; }))
                throw std::runtime_error("Joint chain must be stationary before MoveJ");
            joint_cur_pos = measured.position;
            joint_cur_vel.assign(joint_cur_pos.size(), 0.0);
            joint_cur_acc.assign(joint_cur_pos.size(), 0.0);
            motion_control_pkg::motion::PrecisionApproach approach;
            std::string precision_error;
            const bool precision_ok = motion_control_pkg::motion::planPrecisionApproach(
                joint_cur_pos, angles, action_precision,
                [&](const auto& from, const auto& to, bool slow, auto& p, auto& v, auto& a, std::string& error) {
                    const double scale = slow ? action_precision.speed_scale : 1.0;
                    const int code = m_galgo->computeMoveJTrajectory<LEG_JOINTNUM>(ID_LEG, plan_dt,
                        slow ? std::min(max_velocity*scale,action_precision.velocity_cap) : max_velocity,
                        slow ? std::min(max_acc*scale,action_precision.acceleration_cap) : max_acc,
                        slow ? std::min(max_jerk*scale,action_precision.jerk_cap) : max_jerk,
                        from, std::vector<double>(from.size(),0.0), std::vector<double>(from.size(),0.0),
                        to, p, v, a, motion_rate*scale);
                    if (code != 0) error = "precision Ruckig planning failed: " + std::to_string(code);
                    return code == 0;
                }, approach, precision_error);
            if (!precision_ok) throw std::runtime_error(precision_error);
            precision_gate_ = approach.gate;
            traj_pos_new = std::move(approach.positions);
            traj_vel_new = std::move(approach.velocities);
            traj_acc_new = std::move(approach.accelerations);
            std::vector<double> urdf_velocity;
            if (!m_galgo->getChainVelocityLimits(ID_LEG, urdf_velocity))
                throw std::runtime_error("cannot validate precision trajectory velocity limits");
            for (auto& v : urdf_velocity) v=std::min(v*motion_rate,max_velocity);
            if (!motion_control_pkg::motion::validateCommandDerivatives(traj_pos_new,plan_dt,urdf_velocity,
                    std::vector<double>(LEG_JOINTNUM,max_acc),std::vector<double>(LEG_JOINTNUM,max_jerk),precision_error))
                throw std::runtime_error(precision_error);
            RCLCPP_INFO(rclcpp::get_logger("leg_precision"),
                "MoveJ precision_arrival=%s: goal_tolerance=%.6f rad, slow_suffix=%d, samples=%zu, planned_motion=%.3f s",
                goal->precision_arrival ? "ON" : "OFF", action_precision.completion.position_tolerance,
                precision_gate_ != motion_control_pkg::motion::kNoApproachGate, traj_pos_new.size(),
                (traj_pos_new.size()-1)*plan_dt);

            const double planning_time_seconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - planning_started_at).count();



            motion_control_pkg::motion::checkChainCollision(*m_galgo, goal->enable_collision_check, ID_LEG, traj_pos_new);
            m_traj_pos = traj_pos_new;
            m_traj_vel = traj_vel_new;
            m_traj_acc = traj_acc_new;
            followTrajectoryHandle(
                goal_handle, action_started_at, 0.0, planning_time_seconds);

        } catch (const std::exception &e) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s format %s err:%s", m_module_name, __func__, e.what());
            result->success = ACTION_FAIL;
            result->error_message = "leg module parameter error:" + std::string(e.what());
            if (goal_handle->is_active()) {
                goal_handle->abort(result);
            }
            is_executing_leg_.store(false);  
            return;
        } 

    }

    void MiracleLowerBodyModule::execution_loop_move_pose(std::shared_ptr<GoalHandleMovePose> goal_handle)
    {
        const auto action_started_at = std::chrono::steady_clock::now();
        const auto goal = goal_handle->get_goal();
        auto feedback = std::make_shared<MovePose::Feedback>();
        auto result = std::make_shared<MovePose::Result>();

        // if (checkPowerState(result)) {
        //     return result;
        // }
        float motion_rate = goal->speed;
        auto& tar_pose = goal->target_pose.pose;

        // Preserve the requested pose; infeasible lateral targets must fail IK.
        std::vector<double> target_pose = {tar_pose.position.x, tar_pose.position.y, tar_pose.position.z,
                                          tar_pose.orientation.x, tar_pose.orientation.y, tar_pose.orientation.z, tar_pose.orientation.w};

        
        RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s %s MotionRate: %f", m_module_name, __func__, motion_rate);
        
        if (motion_rate > 1.0 || motion_rate < 0.0) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s %s motion_rate set error, need to set between (0.0, 1.0)", m_module_name, __func__);
            result->success = ACTION_FAIL;
            result->error_message = "speed out of range";
            goal_handle->abort(result);
            is_executing_leg_.store(false);  
            return ;
        }
        if(target_pose[3] == 0.0 && target_pose[4] == 0.0 && target_pose[5] == 0.0 && target_pose[6] == 0.0) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s %s param error: pose is invalid", m_module_name, __func__);
            result->success = ACTION_FAIL;
            result->error_message = "pose invalid";
            goal_handle->abort(result);
            is_executing_leg_.store(false);  
            return ;
        }

        if (!m_bus_manager || !m_bus_manager->enableMotors(m_jointID)) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),
                         "%s refused to start: motor enable safety check failed", m_module_name);
            result->success = ACTION_FAIL;
            result->error_message = "leg motor enable safety check failed";
            goal_handle->abort(result);
            is_executing_leg_.store(false);
            return;
        }

        double plan_dt = 1.0 / TRAJ_FREQ;
        double max_velocity = 1.5 * motion_rate;
        double max_acc = 5 * motion_rate;
        double max_jerk = 10 * motion_rate;

        // current info
        std::vector<double> joint_cur_pos(LEG_JOINTNUM);
        std::vector<double> joint_cur_vel(LEG_JOINTNUM);
        std::vector<double> joint_cur_acc(LEG_JOINTNUM);

        for (int i = 0; i < LEG_JOINTNUM; i++) {
            joint_cur_pos[i] = m_joints_cur_pos[i];
            joint_cur_vel[i] = m_joints_cur_speed[i];
            joint_cur_acc[i] = 0.0;                    //...关节没有
        }

        RCLCPP_WARN(rclcpp::get_logger("lower_body_module"),"%s %s %d cur_vel:[%f,%f, %f, %f]", m_module_name, __func__, m_traj_point_index, joint_cur_vel[0], joint_cur_vel[1], joint_cur_vel[2], joint_cur_vel[3]);
        //     max_acc *= 1.5; 未停止直接重新规划时用
        //     max_jerk *= 1.5;
        // } else {
        try {

            RCLCPP_INFO(rclcpp::get_logger("lower_body_module"),"%s %s %f pose [%f,%f,%f,%f,%f,%f,%f]", m_module_name, __func__, motion_rate, target_pose[0], target_pose[1], target_pose[2], target_pose[3],
                  target_pose[4], target_pose[5], target_pose[6]);

            std::vector<std::vector<double>> traj_pos_new;
            std::vector<std::vector<double>> traj_vel_new;
            std::vector<std::vector<double>> traj_acc_new;

            double ik_time_seconds = 0.0;
            const auto planning_started_at = std::chrono::steady_clock::now();
            motion_control_pkg::execution::JointCompletionFeedback measured;
            std::string measured_error;
            if (!motion_control_pkg::execution::readEthercatChainFeedback(m_bus_manager, m_jointID, measured, measured_error))
                throw std::runtime_error(measured_error);
            if (std::any_of(measured.velocity.begin(), measured.velocity.end(), [](double v) {
                    return std::abs(v) > motion_control_pkg::execution::kBodyStationaryVelocity; }))
                throw std::runtime_error("Joint chain must be stationary before MoveP");
            joint_cur_pos = measured.position;
            joint_cur_vel.assign(joint_cur_pos.size(), 0.0);
            joint_cur_acc.assign(joint_cur_pos.size(), 0.0);
            int all_point_ok = m_galgo->computeMovePTrajectory<LEG_JOINTNUM>(ID_LEG, plan_dt, max_velocity, max_acc, max_jerk, joint_cur_pos, joint_cur_vel,
                                                               joint_cur_acc, target_pose, traj_pos_new, traj_vel_new, traj_acc_new,
                                                               &ik_time_seconds, motion_rate);
            const double planning_and_ik_seconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - planning_started_at).count();
            const double planning_time_seconds = std::max(
                0.0, planning_and_ik_seconds - ik_time_seconds);

            if (0 != all_point_ok) {
                RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s %s Error %d for moveP", m_module_name, __func__, all_point_ok);
                result->success = ACTION_FAIL;
                result->error_message = "leg joint trajectory failed, error:" + std::to_string(all_point_ok);
                goal_handle->abort(result);
                is_executing_leg_.store(false);  
                return;
            }

            motion_control_pkg::motion::checkChainCollision(*m_galgo, goal->enable_collision_check, ID_LEG, traj_pos_new, goal->env_point_cloud);
            m_traj_pos = traj_pos_new;
            m_traj_vel = traj_vel_new;
            m_traj_acc = traj_acc_new;
            followTrajectoryHandle(
                goal_handle, action_started_at, ik_time_seconds,
                planning_time_seconds);

            //测试
            Eigen::Matrix4d T;
            if (m_galgo->getForwardKinematics("base_link", "body_link", T)) {
                RCLCPP_INFO_STREAM(rclcpp::get_logger("lower_body_module"), "T_base_body=\n" << T);
            }

        } catch (const std::exception &e) {
            RCLCPP_ERROR(rclcpp::get_logger("lower_body_module"),"%s format %s err:%s", m_module_name, __func__, e.what());
            result->success = ACTION_FAIL;
            result->error_message = "leg module parameter error:" + std::string(e.what());
            if (goal_handle->is_active()) {
                goal_handle->abort(result);
            }
            is_executing_leg_.store(false);  
            return;
        } 

    }


} // namespace miracle
