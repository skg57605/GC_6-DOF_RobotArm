// gc_arm_hardware 실 ROS 2 API 시험 (CI에서 실행)
//  1) pluginlib로 플러그인 로드 (export/xml 오류 검출)
//  2) 시뮬레이션 버스로 init → configure → activate → read/write → deactivate → cleanup

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gc_arm_hardware/gc_arm_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp_lifecycle/state.hpp"

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{

hardware_interface::ComponentInfo makeJoint(
  const std::string & name, const std::vector<std::pair<std::string, std::string>> & params)
{
  hardware_interface::ComponentInfo j;
  j.name = name;
  j.type = "joint";
  for (const auto & ci : {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY}) {
    hardware_interface::InterfaceInfo i;
    i.name = ci;
    j.command_interfaces.push_back(i);
  }
  for (const auto & si : {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
      hardware_interface::HW_IF_EFFORT, "current", "temperature"})
  {
    hardware_interface::InterfaceInfo i;
    i.name = si;
    j.state_interfaces.push_back(i);
  }
  for (const auto & [k, v] : params) {
    j.parameters[k] = v;
  }
  return j;
}

hardware_interface::HardwareInfo makeInfo()
{
  hardware_interface::HardwareInfo info;
  info.name = "GcArmSystem";
  info.type = "system";
  info.hardware_plugin_name = "gc_arm_hardware/GcArmSystem";
  info.hardware_parameters["can_interface"] = "sim";
  info.hardware_parameters["activate_timeout_ms"] = "500";
  info.joints.push_back(makeJoint("joint1", {{"type", "mock"}}));
  info.joints.push_back(makeJoint("joint2", {{"type", "ak_servo"}, {"can_id", "101"}, {"ratio", "4"},
    {"ak_internal_ratio", "36"}, {"min_position", "-2.0"}, {"max_position", "2.0"},
    {"startup_reference", "0.0"}}));
  info.joints.push_back(makeJoint("joint3", {{"type", "mock"}}));
  info.joints.push_back(makeJoint("joint4", {{"type", "mks"}, {"can_id", "2"}, {"ratio", "20"},
    {"mks_encoder_sign", "-1"}, {"min_position", "-3.0"}, {"max_position", "3.0"}}));
  info.joints.push_back(makeJoint("joint5", {{"type", "mock"}}));
  info.joints.push_back(makeJoint("joint6", {{"type", "mock"}}));
  return info;
}

CallbackReturn callInit(gc_arm_hardware::GcArmSystem & sys, const hardware_interface::HardwareInfo & info)
{
#ifdef GC_ARM_HW_HAS_INTERFACE_PARAMS
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = info;
  return sys.on_init(params);
#else
  return sys.on_init(info);
#endif
}

}  // namespace

TEST(GcArmSystemPlugin, LoadsThroughPluginlib)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  std::shared_ptr<hardware_interface::SystemInterface> plugin;
  ASSERT_NO_THROW(plugin = loader.createSharedInstance("gc_arm_hardware/GcArmSystem"));
  EXPECT_NE(plugin, nullptr);
}

TEST(GcArmSystemPlugin, LifecycleOnSimulatedBus)
{
  gc_arm_hardware::GcArmSystem sys;
  ASSERT_EQ(callInit(sys, makeInfo()), CallbackReturn::SUCCESS);
  EXPECT_EQ(sys.export_state_interfaces().size(), 6u * 5u);
  EXPECT_EQ(sys.export_command_interfaces().size(), 6u * 2u);

  rclcpp_lifecycle::State state;
  ASSERT_EQ(sys.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(sys.on_activate(state), CallbackReturn::SUCCESS);

  const rclcpp::Time t(0, 0, RCL_STEADY_TIME);
  const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);
  for (int i = 0; i < 50; ++i) {
    ASSERT_EQ(sys.read(t, period), return_type::OK) << "cycle " << i;
    ASSERT_EQ(sys.write(t, period), return_type::OK) << "cycle " << i;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(sys.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(sys.on_cleanup(state), CallbackReturn::SUCCESS);
}

TEST(GcArmSystemPlugin, RefusesMksWithoutEncoderSign)
{
  auto info = makeInfo();
  info.joints[3].parameters.erase("mks_encoder_sign");
  gc_arm_hardware::GcArmSystem sys;
  EXPECT_EQ(callInit(sys, info), CallbackReturn::ERROR);
}

TEST(GcArmSystemPlugin, RefusesAkWithoutStartupReferenceWhenRangeSpansTurns)
{
  auto info = makeInfo();
  info.joints[1].parameters.erase("startup_reference");  // ±2 rad × 4 = 2.5 바퀴
  gc_arm_hardware::GcArmSystem sys;
  EXPECT_EQ(callInit(sys, info), CallbackReturn::ERROR);
}

TEST(GcArmSystemPlugin, RefusesVelocityMksWithoutSpeedSign)
{
  auto info = makeInfo();
  info.joints[3].parameters["control"] = "velocity";
  gc_arm_hardware::GcArmSystem sys;
  EXPECT_EQ(callInit(sys, info), CallbackReturn::ERROR);
  info.joints[3].parameters["mks_speed_sign"] = "-1";
  gc_arm_hardware::GcArmSystem ok;
  EXPECT_EQ(callInit(ok, info), CallbackReturn::SUCCESS);
}
