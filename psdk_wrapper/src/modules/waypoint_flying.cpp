/**
 * @file waypoint_flying.cpp
 *
 * @brief Waypoint flying module implementation. This module is responsible for
 * handling the waypoint flying (V2) commands.
 *
 * @author Tommy Persson
 * Contact: tommy.persson@liu.se
 *
 */

#include "dji_waypoint_v2.h"
#include "psdk_wrapper/modules/waypoint_flying.hpp"
#include <unistd.h>
#include <functional>
#include <cmath>

psdk_ros2::WaypointFlyingModule * wfm_pointer;

namespace psdk_ros2
{

WaypointFlyingModule::WaypointFlyingModule(const std::string &name)
    : rclcpp_lifecycle::LifecycleNode(
          name, "",
          rclcpp::NodeOptions().arguments(
              {"--ros-args", "-r",
               name + ":" + std::string("__node:=") + name}))

{
  RCLCPP_INFO(get_logger(), "Creating WaypointFlyingModule");
}

WaypointFlyingModule::~WaypointFlyingModule()
{
  RCLCPP_INFO(get_logger(), "Destroying WaypointFlyingModule");
}

WaypointFlyingModule::CallbackReturn
WaypointFlyingModule::on_configure(const rclcpp_lifecycle::State &state)
{
  (void)state;
  RCLCPP_INFO(get_logger(), "Configuring WaypointFlyingModule");

  state_push_publisher = this->create_publisher<psdk_interfaces::msg::WaypointV2MissionStatePush>("psdk_ros2/waypointV2_mission_state", 10);
  event_push_publisher = this->create_publisher<psdk_interfaces::msg::WaypointV2MissionEventPush>("psdk_ros2/waypointV2_mission_event", 10);

  subscribe_waypoint_v2_event_service = this->create_service<psdk_interfaces::srv::SubscribeWaypointV2Event>("psdk_ros2/waypointV2_subscribeMissionEvent", std::bind(&WaypointFlyingModule::subscribe_waypoint_v2_event_callback, this, std::placeholders::_1, std::placeholders::_2));
  subscribe_waypoint_v2_state_service = this->create_service<psdk_interfaces::srv::SubscribeWaypointV2State>("psdk_ros2/waypointV2_subscribeMissionState", std::bind(&WaypointFlyingModule::subscribe_waypoint_v2_state_callback, this, std::placeholders::_1, std::placeholders::_2));
  pause_waypoint_v2_mission_service = this->create_service<psdk_interfaces::srv::PauseWaypointV2Mission>("psdk_ros2/waypointV2_pauseMission", std::bind(&WaypointFlyingModule::pause_waypoint_v2_mission_callback, this, std::placeholders::_1, std::placeholders::_2));
  resume_waypoint_v2_mission_service = this->create_service<psdk_interfaces::srv::ResumeWaypointV2Mission>("psdk_ros2/waypointV2_resumeMission", std::bind(&WaypointFlyingModule::resume_waypoint_v2_mission_callback, this, std::placeholders::_1, std::placeholders::_2));
  stop_waypoint_v2_mission_service = this->create_service<psdk_interfaces::srv::StopWaypointV2Mission>("psdk_ros2/waypointV2_stopMission", std::bind(&WaypointFlyingModule::stop_waypoint_v2_mission_callback, this, std::placeholders::_1, std::placeholders::_2));
  start_waypoint_v2_mission_service = this->create_service<psdk_interfaces::srv::StartWaypointV2Mission>("psdk_ros2/waypointV2_startMission", std::bind(&WaypointFlyingModule::start_waypoint_v2_mission_callback, this, std::placeholders::_1, std::placeholders::_2));
  download_waypoint_v2_mission_service = this->create_service<psdk_interfaces::srv::DownloadWaypointV2Mission>("psdk_ros2/waypointV2_downloadMission", std::bind(&WaypointFlyingModule::download_waypoint_v2_mission_callback, this, std::placeholders::_1, std::placeholders::_2));
  upload_waypoint_v2_mission_service = this->create_service<psdk_interfaces::srv::UploadWaypointV2Mission>("psdk_ros2/waypointV2_uploadMission", std::bind(&WaypointFlyingModule::upload_waypoint_v2_mission_callback, this, std::placeholders::_1, std::placeholders::_2));
  generate_waypoint_v2_action_service = this->create_service<psdk_interfaces::srv::GenerateWaypointV2Action>("psdk_ros2/waypointV2_generateActions", std::bind(&WaypointFlyingModule::generate_waypoint_v2_action_callback, this, std::placeholders::_1, std::placeholders::_2));
  
  init_waypoint_v2_setting_service = this->create_service<psdk_interfaces::srv::InitWaypointV2Setting>("psdk_ros2/waypointV2_initSetting", std::bind(&WaypointFlyingModule::init_waypoint_v2_setting_callback, this, std::placeholders::_1, std::placeholders::_2));

  
  return CallbackReturn::SUCCESS;
}

WaypointFlyingModule::CallbackReturn
WaypointFlyingModule::on_activate(const rclcpp_lifecycle::State &state)
{
  (void)state;
  RCLCPP_INFO(get_logger(), "Activating WaypointFlyingModule");
  return CallbackReturn::SUCCESS;
}

WaypointFlyingModule::CallbackReturn
WaypointFlyingModule::on_deactivate(const rclcpp_lifecycle::State &state)
{
  (void)state;
  RCLCPP_INFO(get_logger(), "Deactivating WaypointFlyingModule");
  return CallbackReturn::SUCCESS;
}

WaypointFlyingModule::CallbackReturn
WaypointFlyingModule::on_cleanup(const rclcpp_lifecycle::State &state)
{
  (void)state;
  RCLCPP_INFO(get_logger(), "Cleaning up WaypointFlyingModule");
#if 0  
  // ROS 2 subscribers
  flight_control_generic_sub_.reset();
  flight_control_position_yaw_sub_.reset();
  flight_control_velocity_yawrate_sub_.reset();
  flight_control_body_velocity_yawrate_sub_.reset();
  flight_control_rollpitch_yawrate_thrust_sub_.reset();

  // ROS 2 services
  set_home_from_gps_srv_.reset();
  set_home_from_current_location_srv_.reset();
  set_go_home_altitude_srv_.reset();
  get_go_home_altitude_srv_.reset();
  start_go_home_srv_.reset();
  cancel_go_home_srv_.reset();
  obtain_ctrl_authority_srv_.reset();
  release_ctrl_authority_srv_.reset();
  turn_on_motors_srv_.reset();
  turn_off_motors_srv_.reset();
  takeoff_srv_.reset();
  land_srv_.reset();
  cancel_landing_srv_.reset();
  start_confirm_landing_srv_.reset();
  start_force_landing_srv_.reset();
  set_horizontal_vo_obstacle_avoidance_srv_.reset();
  set_horizontal_radar_obstacle_avoidance_srv_.reset();
  set_upwards_vo_obstacle_avoidance_srv_.reset();
  set_upwards_radar_obstacle_avoidance_srv_.reset();
  set_downwards_vo_obstacle_avoidance_srv_.reset();
  get_horizontal_vo_obstacle_avoidance_srv_.reset();
  get_upwards_vo_obstacle_avoidance_srv_.reset();
  get_upwards_radar_obstacle_avoidance_srv_.reset();
  get_downwards_vo_obstacle_avoidance_srv_.reset();
  get_horizontal_radar_obstacle_avoidance_srv_.reset();
#endif  
  return CallbackReturn::SUCCESS;
}

WaypointFlyingModule::CallbackReturn
WaypointFlyingModule::on_shutdown(const rclcpp_lifecycle::State &state)
{
  RCLCPP_INFO(get_logger(), "Shutting down WaypointFlyingModule");
  return CallbackReturn::SUCCESS;
}

bool
WaypointFlyingModule::init()
{
  if (is_module_initialized_)
  {
    RCLCPP_INFO(get_logger(), "HMS already initialized, skipping.");
    return true;
  }

  RCLCPP_INFO(get_logger(), "Initiating Waypoint Flying");
  wfm_pointer = this;

  T_DjiReturnCode resinit = DjiWaypointV2_Init();

  // std::cerr << "INIT***********************resinit: " << resinit << std::endl;

  if (resinit > 0) {
      is_module_initialized_ = false;
      return false;
  }
  
  is_module_initialized_ = true;
  return true;
}

bool
WaypointFlyingModule::deinit()
{
  RCLCPP_INFO(get_logger(), "Deinitializing Waypoint Flying");

  if (ms != nullptr) {
    if (ms->mission) free(ms->mission);
    if (ms->actionList.actions) free(ms->actionList.actions);
    delete ms;
    ms = nullptr;
  }

  T_DjiReturnCode ret = DjiWaypointV2_Deinit();
  if (ret != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
    RCLCPP_ERROR(get_logger(), "DjiWaypointV2_Deinit failed, error code: %ld", ret);
    return false;
  }

  is_module_initialized_ = false;
  return true;
}


void WaypointFlyingModule::subscribe_waypoint_v2_event_callback(
     const std::shared_ptr<psdk_interfaces::srv::SubscribeWaypointV2Event::Request> req,
     std::shared_ptr<psdk_interfaces::srv::SubscribeWaypointV2Event::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "subscribe_waypoint_v2_event_callback");

  res->result = true;
  T_DjiReturnCode ret = DjiWaypointV2_RegisterMissionEventCallback(&event_callback2);
  if (ret != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) res->result = false;
}

T_DjiReturnCode WaypointFlyingModule::state_callback(T_DjiWaypointV2MissionStatePush stateData) {

  return 0;
}
    
T_DjiReturnCode state_callback2(T_DjiWaypointV2MissionStatePush stateData) {
  //RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "state_callback2: %d %d %d",
  // stateData.curWaypointIndex, stateData.state, stateData.velocity);

  psdk_interfaces::msg::WaypointV2MissionStatePush msg;
  msg.common_data_version = 0;
  msg.common_data_len = 0;
  msg.cur_waypoint_index = stateData.curWaypointIndex;
  msg.state = stateData.state; // 0x1 mission prepared; 0x2 enter mission
  msg.velocity = stateData.velocity;

  wfm_pointer->state_push_publisher->publish(msg);
  
  return 0;
}
    
T_DjiReturnCode event_callback2(T_DjiWaypointV2MissionEventPush eventData) {
  psdk_interfaces::msg::WaypointV2MissionEventPush msg;
  msg.event         = eventData.event;
  msg.f_c_timestamp = eventData.FCTimestamp;

  // cada campo del union se asigna solo para el evento que le corresponde
  msg.interrupt_reason       = 0;
  msg.recover_process        = 0;
  msg.finish_reason          = 0;
  msg.waypoint_index         = 0;
  msg.current_mission_exec_num  = 0;
  msg.finished_all_exec_num  = 0;

  switch (eventData.event) {
    case 0x01: // interrupt
      msg.interrupt_reason = eventData.data.interruptReason;
      break;
    case 0x02: // resume
      msg.recover_process = eventData.data.recoverProcess;
      break;
    case 0x03: // stop
      msg.finish_reason = eventData.data.exitReason;
      break;
    case 0x10: // arrival at waypoint
      msg.waypoint_index = eventData.data.waypointIndex;
      break;
    case 0x11: // mission finished
      msg.current_mission_exec_num = eventData.data.T_DjiWaypointV2MissionExecEvent.currentMissionExecTimes;
      msg.finished_all_exec_num    = eventData.data.T_DjiWaypointV2MissionExecEvent.finishedAllMissExecTimes;
      break;
    default:
      break;
  }

  wfm_pointer->event_push_publisher->publish(msg);
  return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}
    
void WaypointFlyingModule::subscribe_waypoint_v2_state_callback(
     const std::shared_ptr<psdk_interfaces::srv::SubscribeWaypointV2State::Request> req,
     std::shared_ptr<psdk_interfaces::srv::SubscribeWaypointV2State::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "subscribe_waypoint_v2_state_callback");

  wfm_pointer = this;

  res->result = true;
  /// T_DjiReturnCode regres = DjiWaypointV2_RegisterMissionStateCallback(std::bind(&WaypointFlyingModule::state_callback, this, std::placeholders::_1));
  // T_DjiReturnCode regres = DjiWaypointV2_RegisterMissionStateCallback([&this](T_DjiWaypointV2MissionStatePush stateData){this->state_callback(stateData)});
  T_DjiReturnCode regres = DjiWaypointV2_RegisterMissionStateCallback(&state_callback2);
  if (regres > 0) {
    res->result = false;
  }
}
    
void WaypointFlyingModule::pause_waypoint_v2_mission_callback(
     const std::shared_ptr<psdk_interfaces::srv::PauseWaypointV2Mission::Request> req,
     std::shared_ptr<psdk_interfaces::srv::PauseWaypointV2Mission::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "pause_waypoint_v2_mission_callback");

  res->result = true;
  T_DjiReturnCode ret = DjiWaypointV2_Pause();
  std::cerr << "pauseres: " << ret << std::endl;
  if (ret != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) res->result = false;
}

void WaypointFlyingModule::resume_waypoint_v2_mission_callback(
     const std::shared_ptr<psdk_interfaces::srv::ResumeWaypointV2Mission::Request> req,
     std::shared_ptr<psdk_interfaces::srv::ResumeWaypointV2Mission::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "resume_waypoint_v2_mission_callback");

  res->result = true;
  T_DjiReturnCode ret = DjiWaypointV2_Resume();
  std::cerr << "resumeres: " << ret << std::endl;
  if (ret != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) res->result = false;
}

void WaypointFlyingModule::start_waypoint_v2_mission_callback(
     const std::shared_ptr<psdk_interfaces::srv::StartWaypointV2Mission::Request> req,
     std::shared_ptr<psdk_interfaces::srv::StartWaypointV2Mission::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "start_waypoint_v2_mission_callback");

  T_DjiReturnCode startres = DjiWaypointV2_Start();
  std::cerr << "startres: " << startres << std::endl;
  res->result = (startres == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS);
}

void WaypointFlyingModule::stop_waypoint_v2_mission_callback(
     const std::shared_ptr<psdk_interfaces::srv::StopWaypointV2Mission::Request> req,
     std::shared_ptr<psdk_interfaces::srv::StopWaypointV2Mission::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "stop_waypoint_v2_mission_callback");

  res->result = true;
  T_DjiReturnCode ret = DjiWaypointV2_Stop();
  std::cerr << "stopres: " << ret << std::endl;
  if (ret != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) res->result = false;
}

void WaypointFlyingModule::download_waypoint_v2_mission_callback(
     const std::shared_ptr<psdk_interfaces::srv::DownloadWaypointV2Mission::Request> req,
     std::shared_ptr<psdk_interfaces::srv::DownloadWaypointV2Mission::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "download_waypoint_v2_mission_callback");

  res->result = true;
}

void WaypointFlyingModule::upload_waypoint_v2_mission_callback(
     const std::shared_ptr<psdk_interfaces::srv::UploadWaypointV2Mission::Request> req,
     std::shared_ptr<psdk_interfaces::srv::UploadWaypointV2Mission::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "upload_waypoint_v2_mission_callback");

  if (ms == nullptr) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "upload_waypoint_v2_mission_callback: mission not initialized, call initSetting first");
    res->result = false;
    return;
  }

  T_DjiReturnCode uploadres = DjiWaypointV2_UploadMission(ms);
  std::cerr << "uploadres: " << uploadres << std::endl;

  res->result = (uploadres == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS);


}

void WaypointFlyingModule::generate_waypoint_v2_action_callback(
     const std::shared_ptr<psdk_interfaces::srv::GenerateWaypointV2Action::Request> req,
     std::shared_ptr<psdk_interfaces::srv::GenerateWaypointV2Action::Response> res) {
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "generate_waypoint_v2_action_callback");  
  res->result = true;    
}

void WaypointFlyingModule::init_waypoint_v2_setting_callback(
     const std::shared_ptr<psdk_interfaces::srv::InitWaypointV2Setting::Request> request,
     std::shared_ptr<psdk_interfaces::srv::InitWaypointV2Setting::Response> response) {

  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "init_waypoint_v2_setting_callback");


  uint16_t polygonNum = request->polygon_num;
  float radius = request->radius;

  srand(int(time(0)));
  
  if (ms != nullptr) {
    if (ms->mission) free(ms->mission);
    if (ms->actionList.actions) free(ms->actionList.actions);
    delete ms;
    ms = nullptr;
  }
  ms = new T_DjiWayPointV2MissionSettings();

  ms->missionID = rand(); // uint32_t
  ms->repeatTimes = request->waypoint_v2_init_settings.repeat_times; // No repeat, 1 = execute to times
  /// ms->finishedAction = DJI_WAYPOINT_V2_FINISHED_NO_ACTION;
  ms->finishedAction = static_cast<E_DJIWaypointV2MissionFinishedAction>(request->waypoint_v2_init_settings.finished_action);
  ms->maxFlightSpeed = request->waypoint_v2_init_settings.max_flight_speed;
  ms->autoFlightSpeed = request->waypoint_v2_init_settings.auto_flight_speed;
  ms->actionWhenRcLost = DJI_WAYPOINT_V2_MISSION_STOP_WAYPOINT_V2_AND_EXECUTE_RC_LOST_ACTION;
  // ms->gotoFirstWaypointMode = DJI_WAYPOINT_V2_MISSION_GO_TO_FIRST_WAYPOINT_MODE_SAFELY;
  // DJI_WAYPOINT_V2_MISSION_GO_TO_FIRST_WAYPOINT_MODE_POINT_TO_POINT
  ms->gotoFirstWaypointMode = static_cast<E_DJIWaypointV2MissionGotoFirstWaypointMode>(request->waypoint_v2_init_settings.goto_first_waypoint_mode);
  ms->missTotalLen = request->waypoint_v2_init_settings.mission.size();

  ms->mission = (T_DjiWaypointV2 *) malloc(ms->missTotalLen*sizeof(T_DjiWaypointV2));

  for (uint16_t i = 0; i < request->waypoint_v2_init_settings.mission.size(); i++) {
    T_DjiWaypointV2 wp;

    static constexpr double DEG2RAD = M_PI / 180.0;
    wp.longitude = request->waypoint_v2_init_settings.mission[i].longitude * DEG2RAD;
    wp.latitude  = request->waypoint_v2_init_settings.mission[i].latitude  * DEG2RAD;
    wp.relativeHeight = request->waypoint_v2_init_settings.mission[i].relative_height;
    wp.waypointType = static_cast<E_DJIWaypointV2FlightPathMode>(request->waypoint_v2_init_settings.mission[i].waypoint_type);
    /// wp.waypointType = DJI_WAYPOINT_V2_FLIGHT_PATH_MODE_GO_TO_POINT_IN_STRAIGHT_AND_STOP;
    wp.headingMode = static_cast<E_DJIWaypointV2HeadingMode>(request->waypoint_v2_init_settings.mission[i].heading_mode);    
    /// wp.headingMode = DJI_WAYPOINT_V2_HEADING_MODE_AUTO;
    wp.config.useLocalCruiseVel = request->waypoint_v2_init_settings.mission[i].config.use_local_cruise_vel;
    wp.config.useLocalMaxVel = request->waypoint_v2_init_settings.mission[i].config.use_local_max_vel;
    wp.dampingDistance = request->waypoint_v2_init_settings.mission[i].damping_distance;
    wp.heading = request->waypoint_v2_init_settings.mission[i].heading;
    wp.turnMode = static_cast<E_DJIWaypointV2TurnMode>(request->waypoint_v2_init_settings.mission[i].turn_mode);  
    /// wp.turnMode = DJI_WAYPOINT_V2_TURN_MODE_UNKNOWN;
    wp.maxFlightSpeed = request->waypoint_v2_init_settings.mission[i].max_flight_speed;
    wp.autoFlightSpeed = request->waypoint_v2_init_settings.mission[i].auto_flight_speed;
    ms->mission[i] = wp;
  }
  
  ///ms->mission =  // T_DjiWaypointV2 *mission;

  T_DJIWaypointV2ActionList alist;
  alist.actions = nullptr;
  alist.actionNum = 0;

  uint16_t actionNum = static_cast<uint16_t>(request->waypoint_v2_init_settings.actions.size());
  if (actionNum > 0) {
    alist.actions = (T_DJIWaypointV2Action *) malloc(actionNum * sizeof(T_DJIWaypointV2Action));
    alist.actionNum = actionNum;
    for (uint16_t i = 0; i < actionNum; i++) {
      const auto & a = request->waypoint_v2_init_settings.actions[i];
      T_DJIWaypointV2Action act{};
      act.actionId = a.action_id;

      using WaypointV2Action = psdk_interfaces::msg::WaypointV2Action;
      using WaypointV2CameraActuator = psdk_interfaces::msg::WaypointV2CameraActuator;
      using WaypointV2AircraftControlActuator = psdk_interfaces::msg::WaypointV2AircraftControlActuator;

      act.trigger.actionTriggerType = a.waypoint_v2_action_trigger_type;
      switch (a.waypoint_v2_action_trigger_type) {
        case WaypointV2Action::DJI_WAYPOINT_V2_ACTION_TRIGGER_TYPE_SAMPLE_REACH_POINT:
          act.trigger.sampleReachPointTriggerParam.waypointIndex = a.waypoint_v2_sample_reach_point_trigger.waypoint_index;
          act.trigger.sampleReachPointTriggerParam.terminateNum  = a.waypoint_v2_sample_reach_point_trigger.terminate_num;
          break;
        case WaypointV2Action::DJI_WAYPOINT_V2_ACTION_TRIGGER_TYPE_ACTION_ASSOCIATED:
          act.trigger.associateTriggerParam.actionAssociatedType = a.waypoint_v2_associate_trigger.action_associated_type;
          act.trigger.associateTriggerParam.waitingTime          = a.waypoint_v2_associate_trigger.waiting_time;
          act.trigger.associateTriggerParam.actionIdAssociated   = a.waypoint_v2_associate_trigger.action_id_associated;
          break;
        case WaypointV2Action::DJI_WAYPOINT_V2_ACTION_TRIGGER_TYPE_INTERVAL:
          act.trigger.intervalTriggerParam.startIndex         = a.waypoint_v2_interval_trigger.start_index;
          act.trigger.intervalTriggerParam.interval           = a.waypoint_v2_interval_trigger.interval;
          act.trigger.intervalTriggerParam.actionIntervalType = a.waypoint_v2_interval_trigger.action_interval_type;
          break;
        case WaypointV2Action::DJI_WAYPOINT_V2_ACTION_TRIGGER_TYPE_TRAJECTORY:
          act.trigger.trajectoryTriggerParam.startIndex = a.waypoint_v2_trajectory_trigger.start_index;
          act.trigger.trajectoryTriggerParam.endIndex   = a.waypoint_v2_trajectory_trigger.end_index;
          break;
        default: break;
      }

      act.actuator.actuatorType  = a.waypoint_v2_action_actuator_type;
      act.actuator.actuatorIndex = 0;
      switch (a.waypoint_v2_action_actuator_type) {
        case WaypointV2Action::DJI_WAYPOINT_V2_ACTION_ACTUATOR_TYPE_CAMERA:
          act.actuator.actuatorIndex = a.waypoint_v2_camera_actuator.actuator_index;
          act.actuator.cameraActuatorParam.operationType =
            static_cast<E_DJIWaypointV2ActionActuatorCameraOperationType>(
              a.waypoint_v2_camera_actuator.dji_waypoint_v2_action_actuator_camera_operation_type);
          if (a.waypoint_v2_camera_actuator.dji_waypoint_v2_action_actuator_camera_operation_type ==
              WaypointV2CameraActuator::DJI_WAYPOINT_V2_ACTION_ACTUATOR_CAMERA_OPERATION_TYPE_FOCUS) {
            act.actuator.cameraActuatorParam.focusParam.focusTarget.x = a.waypoint_v2_camera_actuator.focus_param.x;
            act.actuator.cameraActuatorParam.focusParam.focusTarget.y = a.waypoint_v2_camera_actuator.focus_param.y;
            act.actuator.cameraActuatorParam.focusParam.regionType    = a.waypoint_v2_camera_actuator.focus_param.region_type;
            act.actuator.cameraActuatorParam.focusParam.width         = a.waypoint_v2_camera_actuator.focus_param.width;
            act.actuator.cameraActuatorParam.focusParam.height        = a.waypoint_v2_camera_actuator.focus_param.height;
          } else if (a.waypoint_v2_camera_actuator.dji_waypoint_v2_action_actuator_camera_operation_type ==
                     WaypointV2CameraActuator::DJI_WAYPOINT_V2_ACTION_ACTUATOR_CAMERA_OPERATION_TYPE_FOCAL_LENGTH) {
            act.actuator.cameraActuatorParam.zoomParam.focalLength = a.waypoint_v2_camera_actuator.zoom_param.focal_length;
          }
          break;
        case WaypointV2Action::DJI_WAYPOINT_V2_ACTION_ACTUATOR_TYPE_GIMBAL:
          act.actuator.actuatorIndex = a.waypoint_v2_gimbal_actuator.actuator_index;
          act.actuator.gimbalActuatorParam.operationType =
            static_cast<E_DJIWaypointV2ActionActuatorGimbalOperationType>(
              a.waypoint_v2_gimbal_actuator.dji_waypoint_v2_action_actuator_gimbal_operation_type);
          act.actuator.gimbalActuatorParam.rotation.x         = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.x;
          act.actuator.gimbalActuatorParam.rotation.y         = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.y;
          act.actuator.gimbalActuatorParam.rotation.z         = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.z;
          act.actuator.gimbalActuatorParam.rotation.ctrl_mode = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.ctrl_mode;
          act.actuator.gimbalActuatorParam.rotation.rollCmdIgnore = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.roll_cmd_ignore;
          act.actuator.gimbalActuatorParam.rotation.pitchCmdIgnore= a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.pitch_cmd_ignore;
          act.actuator.gimbalActuatorParam.rotation.yawCmdIgnore  = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.yaw_cmd_ignore;
          act.actuator.gimbalActuatorParam.rotation.absYawModeRef = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.abs_yaw_mode_ref;
          act.actuator.gimbalActuatorParam.rotation.durationTime  = a.waypoint_v2_gimbal_actuator.waypoint_v2_gimbal_actuator_rotation_param.duration_time;
          break;
        case WaypointV2Action::DJI_WAYPOINT_V2_ACTION_ACTUATOR_TYPE_AIRCRAFT_CONTROL:
          act.actuator.aircraftControlActuatorParam.operationType =
            static_cast<E_DJIWaypointV2ActionActuatorAircraftControlOperationType>(
              a.waypoint_v2_aircraft_control_actuator.dji_waypoint_v2_action_actuator_aircraft_control_operation_type);
          if (a.waypoint_v2_aircraft_control_actuator.dji_waypoint_v2_action_actuator_aircraft_control_operation_type ==
              WaypointV2AircraftControlActuator::DJI_WAYPOINT_V2_ACTION_ACTUATOR_AIRCRAFT_CONTROL_OPERATION_TYPE_ROTATE_YAW) {
            act.actuator.aircraftControlActuatorParam.yawRotatingParam.isRelative =
              a.waypoint_v2_aircraft_control_actuator.waypoint_v2_aircraft_control_actuator_rotate_heading.is_relative;
            act.actuator.aircraftControlActuatorParam.yawRotatingParam.yaw =
              a.waypoint_v2_aircraft_control_actuator.waypoint_v2_aircraft_control_actuator_rotate_heading.yaw;
          } else if (a.waypoint_v2_aircraft_control_actuator.dji_waypoint_v2_action_actuator_aircraft_control_operation_type ==
                     WaypointV2AircraftControlActuator::DJI_WAYPOINT_V2_ACTION_ACTUATOR_AIRCRAFT_CONTROL_OPERATION_TYPE_FLYING_CONTROL) {
            act.actuator.aircraftControlActuatorParam.flyControlParam.isStartFlying =
              a.waypoint_v2_aircraft_control_actuator.waypoint_v2_aircraft_control_actuator_flying.is_start_flying;
          }
          break;
        default: break;
      }
      alist.actions[i] = act;
    }
  }

  ms->actionList = alist;

  if (request->upload_after_init) {
    T_DjiReturnCode uploadres = DjiWaypointV2_UploadMission(ms);
    std::cerr << "uploadres (auto): " << uploadres << std::endl;
    response->result = (uploadres == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS);
  } else {
    response->result = true;
  }
}




}
