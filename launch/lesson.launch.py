from ast import literal_eval

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def lesson_nodes(context):
    package = 'franka_state_feedback'
    joints = ParameterValue(LaunchConfiguration('joints'), value_type=list[int]).evaluate(context)
    if not joints or len(set(joints)) != len(joints) or any(not 1 <= joint <= 7 for joint in joints):
        raise ValueError('joints must contain unique Panda joint numbers from 1 through 7')
    controller_parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in ('target_rad', 'kp', 'kd')
    }
    controller_parameters['joints'] = joints
    targets_argument = LaunchConfiguration('targets_rad').perform(context)
    if targets_argument:
        targets = literal_eval(targets_argument)
        if (not isinstance(targets, list) or len(targets) != len(joints)
                or any(type(target) not in (int, float) for target in targets)):
            raise ValueError('targets_rad must contain one numeric angle for each selected joint')
        controller_parameters['targets_rad'] = [float(target) for target in targets]

    simulator = Node(
        package=package, executable='simulator', namespace=package, output='screen',
        parameters=[{
            'backend': ParameterValue(LaunchConfiguration('backend'), value_type=str),
            'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool),
            'joints': joints,
        }],
    )
    controller = Node(
        package=package, executable='controller', namespace=package, output='screen',
        parameters=[controller_parameters],
    )
    observer = Node(
        package=package, executable='observer', namespace=package, output='screen',
        parameters=[{
            name: ParameterValue(LaunchConfiguration(name), value_type=float)
            for name in ('position_gain', 'velocity_gain')
        }],
    )
    return [
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[Shutdown()])),
        RegisterEventHandler(OnProcessExit(target_action=controller, on_exit=[Shutdown()])),
        simulator,
        observer,
        controller,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='linear', choices=['linear', 'pybullet']),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('joints', default_value='[1, 2, 4]', description='Panda joint numbers in command order.'),
        DeclareLaunchArgument('targets_rad', default_value='', description='Optional list of angles in the same order as joints.'),
        DeclareLaunchArgument('target_rad', default_value='0.6', description='Joint 1 target when targets_rad is omitted.'),
        DeclareLaunchArgument('kp', default_value='16.0'),
        DeclareLaunchArgument('kd', default_value='8.0'),
        DeclareLaunchArgument('position_gain', default_value='24.0', description='Continuous observer gain for the position equation.'),
        DeclareLaunchArgument('velocity_gain', default_value='140.0', description='Continuous observer gain for the velocity equation.'),
        OpaqueFunction(function=lesson_nodes),
    ])
