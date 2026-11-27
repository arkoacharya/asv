// component_runner: run one ROS 2 component as its own process, on a multi-threaded executor.
//
//   component_runner <package> <plugin class> [--ros-args ...]
//   e.g. component_runner depthai_ros_driver_v3 depthai_ros_driver::Driver --ros-args -r __node:=oak --params-file oak.yaml
//
// Why not `component_container` + LoadComposableNodes: launch's respawn restarts only the
// container process, so the components are not loaded again; reloading from an
// OnProcessStart handler races with DDS discovery of the dead container (its load_node
// service stays "available" for seconds after a crash) and can hang. Here the component is
// created in main(), so `respawn=True` brings back the whole thing, every time.
//
// Why not the `driver` executable rclcpp_components generates for the plugin: it spins a
// single-threaded executor, and depthai_ros_driver_v3 blocks a callback while it waits for
// the USB device; with one thread its parameter and start/stop services stop answering
// exactly when the watchdog and horizon_ae need them.
//
// The process's --ros-args (name remap, parameter files, topic remaps) apply to the
// component, as they would to a standalone node. Intra-process communication is on, so
// further components can be added to this process later without copying images.
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "ament_index_cpp/get_resource.hpp"
#include "class_loader/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/node_factory.hpp"

namespace
{
std::string findLibrary(const std::string & package, const std::string & plugin)
{
  std::string content, base_path;
  if (!ament_index_cpp::get_resource("rclcpp_components", package, content, &base_path)) {
    throw std::runtime_error("package '" + package + "' registers no rclcpp components (is it installed and sourced?)");
  }
  std::istringstream lines(content);
  std::string line;
  while (std::getline(lines, line)) {
    const auto sep = line.find(';');
    if (sep != std::string::npos && line.substr(0, sep) == plugin) {
      const std::string lib = line.substr(sep + 1);
      return lib.empty() || lib.front() == '/' ? lib : base_path + "/" + lib;
    }
  }
  throw std::runtime_error("package '" + package + "' has no component '" + plugin + "'");
}
}  // namespace

int main(int argc, char ** argv)
{
  const std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() < 3) {
    fprintf(stderr, "usage: component_runner <package> <plugin class> [--ros-args ...]\n");
    return 2;
  }
  const std::string package = args[1], plugin = args[2];
  auto logger = rclcpp::get_logger("component_runner");
  int status = 0;
  try {
    const std::string library = findLibrary(package, plugin);
    class_loader::ClassLoader loader(library);
    auto factory = loader.createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<" + plugin + ">");
    auto wrapper = factory->create_node_instance(rclcpp::NodeOptions().use_intra_process_comms(true));
    RCLCPP_INFO(logger, "running %s from %s", plugin.c_str(), library.c_str());
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(wrapper.get_node_base_interface());
    exec.spin();
    exec.remove_node(wrapper.get_node_base_interface());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger, "%s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
