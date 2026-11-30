#include <gtest/gtest.h>
#include <rpp_ros2/adapter_runtime.hpp>
#include <rpp_ros2/transform_context.hpp>

TEST(AdapterRuntime, BorrowedNodeIsSharedWithoutTakingItsContextOwnership)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context);
  auto host = std::make_shared<rclcpp::Node>("adapter_host", options);
  {
    auto binding = rpp_ros2::bind_adapter_runtime(*host, "borrowed_test");
    auto plugin = rpp_ros2::acquire_adapter_runtime("unused_fallback", options, "borrowed_test");
    EXPECT_EQ(binding, plugin);
    EXPECT_EQ(&plugin->node(), host.get());
    auto transforms = rpp_ros2::acquire_transform_context(binding);
    EXPECT_EQ(transforms, rpp_ros2::acquire_transform_context(plugin));
    auto other = std::make_shared<rclcpp::Node>("other_host", options);
    EXPECT_THROW(rpp_ros2::bind_adapter_runtime(*other, "borrowed_test"), std::invalid_argument);
  }
  EXPECT_TRUE(context->is_valid());
  host.reset();
  context->shutdown("Test complete");
}

TEST(AdapterRuntime, OwnedNodeUsesTheRequiredNameAndNodeOptions)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context).arguments({"--ros-args", "-r", "__ns:=/sensors"});
  {
    auto runtime = rpp_ros2::acquire_adapter_runtime("imu_host", options, "owned_test");
    EXPECT_STREQ(runtime->node().get_name(), "imu_host");
    EXPECT_STREQ(runtime->node().get_namespace(), "/sensors");
    EXPECT_EQ(runtime, rpp_ros2::acquire_adapter_runtime("imu_host", options, "owned_test"));
  }
  EXPECT_TRUE(context->is_valid());
  context->shutdown("Test complete");
}

TEST(AdapterRuntime, StandaloneNodeOwnsAPrivateContextAndReleasesTheGroup)
{
  rclcpp::Context::SharedPtr context;
  {
    auto runtime = rpp_ros2::acquire_adapter_runtime(
      "standalone_adapter", rclcpp::NodeOptions{}, "standalone_test");
    context = runtime->node().get_node_base_interface()->get_context();
    EXPECT_TRUE(context->is_valid());
    EXPECT_THROW(rpp_ros2::acquire_adapter_runtime("", rclcpp::NodeOptions{}, "standalone_test"),
      std::invalid_argument);
  }
  EXPECT_FALSE(context->is_valid());
  auto replacement = rpp_ros2::acquire_adapter_runtime(
    "replacement_adapter", rclcpp::NodeOptions{}, "standalone_test");
  EXPECT_STREQ(replacement->node().get_name(), "replacement_adapter");
}
