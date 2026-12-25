// Runs a Hyla-SLAM behaviour tree without the Coral CLI.
//
// The authors' example (swanbeck/coral_examples, hyla_slam/bt.xml) uses the behaviours of this repository, which are
// loaded here unchanged from their plugin library with the prefix "hyla_slam_", and three behaviours of other
// packages whose source is not public. Those three are REPLACEMENTS written for this replication:
//   watertender_GetPointCloudData   newest cloud of a topic for which the pose map <- sensor is known
//   dummy_RunningIsFailure          decorator: a child that is still running counts as a failure
//   remote_WaitForRemoteTrigger     running until a message arrives on /<process_identifier>
//
// Usage: bt_runner <tree.xml> <libhyla_slam_behaviors.so>
#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using sensor_msgs::msg::PointCloud2;
using geometry_msgs::msg::TransformStamped;

struct Shared {
    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::Buffer> tf;
    std::unique_ptr<tf2_ros::TransformListener> listener;
    std::string map_frame;
    std::string robot_frame;
    std::mutex mutex;
    std::deque<PointCloud2::ConstSharedPtr> clouds;
    rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub;
};

class GetPointCloudData : public BT::SyncActionNode {
public:
    GetPointCloudData(const std::string &name, const BT::NodeConfig &config, std::shared_ptr<Shared> shared)
    : BT::SyncActionNode(name, config), shared_(std::move(shared)) {}

    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<std::string>("topic"),
            BT::OutputPort<std::shared_ptr<PointCloud2>>("cloud"),
            BT::OutputPort<std::shared_ptr<TransformStamped>>("local_transform"),
            BT::OutputPort<std::shared_ptr<TransformStamped>>("global_transform"),
        };
    }

    BT::NodeStatus tick() override
    {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        for (auto it = shared_->clouds.rbegin(); it != shared_->clouds.rend(); ++it) {
            const auto &cloud = *it;
            const rclcpp::Time stamp(cloud->header.stamp);
            try {
                // IndexData uses (local * global)^-1 as the pose map <- sensor, so local is sensor <- robot
                // and global is robot <- map.
                auto global = shared_->tf->lookupTransform(shared_->robot_frame, shared_->map_frame, stamp);
                auto local = shared_->tf->lookupTransform(cloud->header.frame_id, shared_->robot_frame, stamp);
                setOutput("cloud", std::make_shared<PointCloud2>(*cloud));
                setOutput("local_transform", std::make_shared<TransformStamped>(local));
                setOutput("global_transform", std::make_shared<TransformStamped>(global));
                return BT::NodeStatus::SUCCESS;
            } catch (const tf2::TransformException &) {
                continue;  // no pose for this cloud yet: try the one before
            }
        }
        return BT::NodeStatus::FAILURE;
    }

private:
    std::shared_ptr<Shared> shared_;
};

class RunningIsFailure : public BT::DecoratorNode {
public:
    RunningIsFailure(const std::string &name, const BT::NodeConfig &config) : BT::DecoratorNode(name, config) {}
    static BT::PortsList providedPorts() { return {}; }

    BT::NodeStatus tick() override
    {
        setStatus(BT::NodeStatus::RUNNING);
        const auto status = child_node_->executeTick();
        // the child is not reset while it runs, so its clock goes on
        return status == BT::NodeStatus::RUNNING ? BT::NodeStatus::FAILURE : status;
    }
};

class WaitForTrigger : public BT::StatefulActionNode {
public:
    WaitForTrigger(const std::string &name, const BT::NodeConfig &config, rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config), triggered_(std::make_shared<std::atomic<bool>>(false))
    {
        const auto id = getInput<std::string>("process_identifier").value_or("stop_slam");
        auto flag = triggered_;
        sub_ = node->create_subscription<std_msgs::msg::Empty>(
            "/" + id, rclcpp::QoS(1).transient_local(), [flag](std_msgs::msg::Empty::ConstSharedPtr) { *flag = true; });
    }
    static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("process_identifier")}; }
    BT::NodeStatus onStart() override { return onRunning(); }
    BT::NodeStatus onRunning() override { return *triggered_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING; }
    void onHalted() override {}

private:
    std::shared_ptr<std::atomic<bool>> triggered_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() != 3) {
        fprintf(stderr, "usage: bt_runner <tree.xml> <behaviour plugin .so>\n");
        return 2;
    }

    auto shared = std::make_shared<Shared>();
    shared->node = rclcpp::Node::make_shared("bt_runner");
    shared->map_frame = shared->node->declare_parameter<std::string>("fixed_frame", "map");
    shared->robot_frame = shared->node->declare_parameter<std::string>("robot_frame", "os_sensor");
    const auto topic = shared->node->declare_parameter<std::string>("topic", "/ouster/points");
    shared->tf = std::make_unique<tf2_ros::Buffer>(shared->node->get_clock());
    shared->listener = std::make_unique<tf2_ros::TransformListener>(*shared->tf);
    shared->cloud_sub = shared->node->create_subscription<PointCloud2>(
        topic, rclcpp::QoS(5).reliable(), [shared](PointCloud2::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(shared->mutex);
            shared->clouds.push_back(msg);
            while (shared->clouds.size() > 5) { shared->clouds.pop_front(); }
        });

    // behaviours of this repository, with the prefix which the Coral executor gives them
    BT::BehaviorTreeFactory plugin;
    plugin.registerFromPlugin(args[2]);
    BT::BehaviorTreeFactory factory;
    int loaded = 0;
    for (const auto &[id, manifest] : plugin.manifests()) {
        if (plugin.builtinNodes().count(id) > 0) { continue; }
        auto renamed = manifest;
        renamed.registration_ID = "hyla_slam_" + id;
        factory.registerBuilder(renamed, plugin.builders().at(id));
        ++loaded;
    }
    RCLCPP_INFO(shared->node->get_logger(), "Loaded %d behaviors from %s", loaded, args[2].c_str());
    factory.registerNodeType<GetPointCloudData>("watertender_GetPointCloudData", shared);
    factory.registerNodeType<RunningIsFailure>("dummy_RunningIsFailure");
    factory.registerNodeType<WaitForTrigger>("remote_WaitForRemoteTrigger", shared->node);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(shared->node);
    std::thread spinner([&executor]() { executor.spin(); });

    auto tree = factory.createTreeFromFile(args[1]);
    rclcpp::sleep_for(std::chrono::seconds(1));
    const auto status = tree.tickWhileRunning();
    const bool ok = status == BT::NodeStatus::SUCCESS;
    RCLCPP_INFO(shared->node->get_logger(), "Behavior tree finished: %s", ok ? "SUCCESS" : "FAILURE");

    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return ok ? 0 : 1;
}
