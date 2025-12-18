#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

class MinimalMoveItNode : public rclcpp::Node
{
public:
  MinimalMoveItNode()
  : Node("minimal_moveit_planner")
  {
    init_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&MinimalMoveItNode::init_moveit, this)
    );
  }

private:
  rclcpp::TimerBase::SharedPtr init_timer_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;

  void init_moveit()
  {
    try
    {
      move_group_ =
        std::make_unique<moveit::planning_interface::MoveGroupInterface>(
          shared_from_this(),
          "iiwa_arm"
        );

      RCLCPP_INFO(get_logger(), "MoveGroupInterface initialized");

      init_timer_->cancel();
      plan_and_execute();
    }
    catch (const std::exception &)
    {
      RCLCPP_INFO(get_logger(), "Waiting for move_group...");
    }
  }

  void plan_and_execute()
  {
    std::vector<double> joint_goal = {
      0.0, -1.57, 0.0, -1.57, 0.0, 0.0, 0.0
    };

    move_group_->setJointValueTarget(joint_goal);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (move_group_->plan(plan) ==
        moveit::planning_interface::MoveItErrorCode::SUCCESS)
    {
      move_group_->asyncExecute(plan);
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "Motion planning failed");
    }
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  
  auto node = std::make_shared<MinimalMoveItNode>();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
