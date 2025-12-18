#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ros2_kdl_package/action/kdl_feedback.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "Eigen/Dense"
#include <utility>
#include <limits>
#include <random>



class StartActionClient : public rclcpp::Node
{
public:
    using KdlFeedback = ros2_kdl_package::action::KdlFeedback;
    using GoalHandleStart = rclcpp_action::ClientGoalHandle<KdlFeedback>;

    StartActionClient() : Node("process_supervisor_action_client")
    {
        client_ = rclcpp_action::create_client<KdlFeedback>(this, "kdl_feedback");

        arucoSubscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/aruco_single/pose", 10,
            std::bind(&StartActionClient::aruco_pose_subscriber, this, std::placeholders::_1));

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000),
            std::bind(&StartActionClient::timer_callback, this)
        );

        robot_status = "IDLE";
        process_status = "START";

        std::cout << "Debug mode? (1 for yes, 0 for no): ";
        std::cin >> debug_mode;
        if(debug_mode){
            RCLCPP_INFO(this->get_logger(), "Debug mode is ON");
        }else{
            RCLCPP_INFO(this->get_logger(), "Debug mode is OFF");
        }
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp_action::Client<KdlFeedback>::SharedPtr client_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr arucoSubscriber_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    Eigen::Vector4d marker_orientation;
    bool debug_mode;
    float box_height = 0.37;

    void timer_callback()
    {
        while(debug_mode)
        {
            wait_for_user();

            double x, y, z;
            std::cout << "Enter goal coordinates (x y z): ";
            std::cin >> x >> y >> z;

            send_goal({x, y, z});
        }

        if (process_status == "START" )
        {
            RCLCPP_INFO(this->get_logger(), "Process started. The drone is pushing the box to position.");

            publish_cmd_vel(0.4, 0.0); 

            position_threshold_random = random_final_pos();

            RCLCPP_INFO(this->get_logger(), "Random target position for the box along x-axis: %f", position_threshold_random);

            process_status = "DRONE_PUSH_1";

        }
        else if (process_status == "DRONE_PUSH_1")
        {
            RCLCPP_INFO(this->get_logger(), "Drone pushing the box...");

            if (marker_pose[0] != 0 && marker_pose[0] >= position_threshold_random) 
            {
                publish_cmd_vel(-0.1, 0.0); 
                //wait a bit to stabilize
                rclcpp::sleep_for(std::chrono::milliseconds(500));
                publish_cmd_vel(0.0, 0.0);
                RCLCPP_INFO(this->get_logger(), "Box reached the random target position.");

                process_status = "POSITIONING_ROBOT";
            }
        }
        else if (process_status == "POSITIONING_ROBOT")
        {
            RCLCPP_INFO(this->get_logger(), "Positioning robot");
            if (robot_status == "IDLE" && position_reached_count == 0)
            {
                
                if(marker_pose[0]!=0.0 && marker_pose[1]!=0.0 && marker_pose[2]!=0.0){

                auto [x_r, y_r] = cameraToRobot(marker_pose[0], marker_pose[1]);
                double z_r = box_height + 0.2;
                //RCLCPP_INFO(this->get_logger(), "Aruco Marker Position in Camera Frame x: %f, y: %f, z: %f", marker_pose[0], marker_pose[1], marker_pose[2]);

                //RCLCPP_INFO(this->get_logger(), "Transformed Robot Coordinates x: %f, y: %f, z: %f", x_r, y_r, z_r);
                

                RCLCPP_INFO(this->get_logger(), "Sending goal to position x: %f, y: %f, z: %f", x_r, y_r, z_r);

                send_goal({x_r, y_r, z_r});
                }
            }
            else if(robot_status == "IDLE" && position_reached_count == 1){
                if(marker_pose[0]!=0.0 && marker_pose[1]!=0.0 && marker_pose[2]!=0.0){

                auto [x_r, y_r] = cameraToRobot(marker_pose[0], marker_pose[1]);
                double z_r = box_height;
                //RCLCPP_INFO(this->get_logger(), "Aruco Marker Position in Camera Frame x: %f, y: %f, z: %f", marker_pose[0], marker_pose[1], marker_pose[2]);

                //RCLCPP_INFO(this->get_logger(), "Transformed Robot Coordinates x: %f, y: %f, z: %f", x_r, y_r, z_r);
                

                RCLCPP_INFO(this->get_logger(), "Sending goal to position x: %f, y: %f, z: %f", x_r, y_r, z_r);

                send_goal({x_r, y_r, z_r});
                }
            }
            else if(robot_status == "IDLE" && position_reached_count == 2){
                if(marker_pose[0]!=0.0 && marker_pose[1]!=0.0 && marker_pose[2]!=0.0){

                auto [x_r, y_r] = cameraToRobot(marker_pose[0], marker_pose[1]);
                double z_r = box_height+ 0.2;
                //RCLCPP_INFO(this->get_logger(), "Aruco Marker Position in Camera Frame x: %f, y: %f, z: %f", marker_pose[0], marker_pose[1], marker_pose[2]);

                //RCLCPP_INFO(this->get_logger(), "Transformed Robot Coordinates x: %f, y: %f, z: %f", x_r, y_r, z_r);
                

                RCLCPP_INFO(this->get_logger(), "Sending goal to position x: %f, y: %f, z: %f", x_r, y_r, z_r);

                send_goal({x_r, y_r, z_r});
                }
            }
            else if(robot_status == "IDLE" && position_reached_count == 3){
                RCLCPP_INFO(this->get_logger(), "Task completed. Removing pallet");
                process_status = "DRONE_PUSH_2";
            }
        }
        else if(process_status == "DRONE_PUSH_2" )
        {
            process_status == "END";    
            RCLCPP_INFO(this->get_logger(), "Process completed.");
        }
        /*
        else if (process_status == "DRONE_PUSH_2" )
        {
            RCLCPP_INFO(this->get_logger(), "Drone pushing the box to the pallet...");

            publish_cmd_vel(0.4, 0.0); 

            if (marker_pose[0] != 0 && marker_pose[0] >= 1.5) 
            {
                publish_cmd_vel(-0.1, 0.0); 
                //wait a bit to stabilize
                rclcpp::sleep_for(std::chrono::milliseconds(500));
                publish_cmd_vel(0.0, 0.0);
                RCLCPP_INFO(this->get_logger(), "Box reached the pallet position.");

                process_status = "END";
            }
        }
        else if (process_status == "END" )
        {
            RCLCPP_INFO(this->get_logger(), "Process completed.");
            process_status = "COMPLETED";
        }
            */
    }
    void send_goal(const std::vector<double> & end_position)
    {
        if (end_position.size() != 3) {
            RCLCPP_ERROR(get_logger(), "end_position must have size 3");
            return;
        }

        if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
            RCLCPP_ERROR(get_logger(), "Action server not available after waiting");
            return;
        }

        KdlFeedback::Goal goal_msg;
        goal_msg.target_position = {
            end_position[0],
            end_position[1],
            end_position[2]
        };

        robot_status = "MOVING";

        auto options = rclcpp_action::Client<KdlFeedback>::SendGoalOptions();

        options.goal_response_callback =
            [this](std::shared_ptr<GoalHandleStart> handle) {
                if (!handle) {
                    RCLCPP_ERROR(get_logger(), "Goal rejected by server");
                } else {
                    RCLCPP_INFO(get_logger(), "Goal accepted");
                }
            };

        options.feedback_callback =
            [this](GoalHandleStart::SharedPtr,
                   const std::shared_ptr<const KdlFeedback::Feedback> feedback) {
/*
                    RCLCPP_INFO(
                    get_logger(),
                    "Error Feedback: [%f, %f, %f, %f, %f, %f, %f]",
                    feedback->current_error[0],
                    feedback->current_error[1],
                    feedback->current_error[2],
                    feedback->current_error[3],
                    feedback->current_error[4],
                    feedback->current_error[5],
                    feedback->current_error[6]);
*/
            };

        options.result_callback =
            [this](const GoalHandleStart::WrappedResult & result) {
                RCLCPP_INFO(
                    get_logger(),
                    "Result received: completed=%d",
                    result.result->completed);
                robot_status = "IDLE";
                position_reached_count += 1;
            };

        client_->async_send_goal(goal_msg, options);
    }

    void publish_cmd_vel(double linear_x, double angular_z)
    {
        geometry_msgs::msg::Twist msg;
        msg.linear.x  = linear_x;
        msg.linear.y  = 0.0;
        msg.linear.z  = 0.0;

        msg.angular.x = 0.0;
        msg.angular.y = 0.0;
        msg.angular.z = angular_z;

        cmd_vel_pub_->publish(msg);

        RCLCPP_INFO(
            this->get_logger(),
            "Published cmd_vel: linear.x=%.3f angular.z=%.3f",
            linear_x, angular_z
        );
    }


    void wait_for_user()
    {
        std::cout << "Press ENTER to continue..." << std::endl;
        // If a previous `operator>>` read left a trailing '\n' in the buffer,
        // `get()` would consume it immediately and appear to "not stop".
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cin.get();
    }



    std::pair<double, double> cameraToRobot(double x_c, double y_c)
    {
        const double s  = 1.0;
        const double tx = 1.0;
        const double ty = 0.7;

        double x_r = s * x_c + tx;
        double y_r = s * y_c + ty;

        return {x_r, y_r};
    }


    void aruco_pose_subscriber(
        const geometry_msgs::msg::PoseStamped & pose_msg)
    {
        marker_pose[0] = pose_msg.pose.position.x;
        marker_pose[1] = pose_msg.pose.position.y;
        marker_pose[2] = pose_msg.pose.position.z;

        marker_orientation <<  pose_msg.pose.orientation.x,
                               pose_msg.pose.orientation.y,
                               pose_msg.pose.orientation.z,
                               pose_msg.pose.orientation.w;



        //RCLCPP_INFO(this->get_logger(), "Aruco Marker Position x: %f", marker_pose[0]);                
        //RCLCPP_INFO(this->get_logger(), "Aruco Marker Position y: %f", marker_pose[1]);                
        //RCLCPP_INFO(this->get_logger(), "Aruco Marker Position z: %f", marker_pose[2]);    
    }

    static double random_final_pos()
    {
        thread_local std::mt19937 rng{std::random_device{}()};
        thread_local std::uniform_real_distribution<double> dist(-0.4, 0.4);
        return dist(rng);
    }

    std::string robot_status;
    std::string process_status;
    uint position_reached_count = 0;
    double position_threshold_random;
    Eigen::Vector3d marker_pose;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<StartActionClient>());
    rclcpp::shutdown();
    return 0;
}
