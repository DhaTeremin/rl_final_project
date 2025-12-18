from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                "xacro ",
                PathJoinSubstitution([
                    FindPackageShare("iiwa_description"),
                    "config",
                    "iiwa.config.xacro"
                ])
            ]),
            value_type=str
        )
    }

    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            Command([
                "xacro ",
                PathJoinSubstitution([
                    FindPackageShare("iiwa_description"),
                    "srdf",
                    "iiwa.srdf.xacro"
                ]),
                " name:=iiwa prefix:="
            ]),
            value_type=str
        )
    }

    kinematics_yaml = PathJoinSubstitution([
        FindPackageShare("iiwa_description"),
        "moveit2",
        "kinematics.yaml"
    ])

    controllers_yaml = PathJoinSubstitution([
        FindPackageShare("iiwa_description"),
        "moveit2",
        "iiwa_moveit_controller_config.yaml"
    ])

    return LaunchDescription([

        # ---- MoveIt server (MANDATORY) ----
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            namespace="iiwa",
            output="screen",
            parameters=[
                robot_description,
                robot_description_semantic,
                kinematics_yaml,
                controllers_yaml,
            ],
            remappings=[
                ("/joint_states", "/iiwa/joint_states")
            ],
        ),

        # ---- Your planning / execution node ----
        Node(
            package="process_supervisor",
            executable="supervisor",
            namespace="iiwa",
            name="minimal_moveit_planner",
            output="screen",
            parameters=[
                robot_description,
                robot_description_semantic,
                kinematics_yaml,
                controllers_yaml,
            ],
            remappings=[
                ("/joint_states", "/iiwa/joint_states")
            ],
        ),
    ])
