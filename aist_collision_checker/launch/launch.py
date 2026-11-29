from launch                            import LaunchDescription
from launch.actions                    import (SetLaunchConfiguration,
                                               OpaqueFunction)
from launch.substitutions              import (LaunchConfiguration,
                                               PathJoinSubstitution)
from launch.conditions                 import UnlessCondition
from launch_ros.actions                import Node, LoadComposableNodes
from launch_ros.substitutions          import FindPackageShare
from launch_ros.descriptions           import ComposableNode
from launch_ros.parameter_descriptions import ParameterFile
from aist_bringup.launch_common        import declare_launch_arguments

launch_arguments = [
    {
        'name':        'robot_name',
        'default':     'b_bot',
        'description': 'name of the robot'
    },
    {
        'name':        'settings_file',
        'default':     PathJoinSubstitution([
                           FindPackageShare('aist_collision_checker'),
                           'config', 'default.yaml']),
        'description': 'Name of the hardware configuration'
    },
    {
        'name':        'external_container',
        'default':     'true',
        'description': 'use external container launched in advance',
        'choices':     ['true', 'false', 'True', 'False']
    },
    {
        'name':        'container',
        'default':     'cameras_container',
        'description': 'name of internal or external component container'
    },
    {
        'name':        'log_level',
        'default':     'info',
        'description': 'debug log level',
        'choices':     ['debug', 'info', 'warn', 'error', 'fatal']
    },
    {
        'name':        'output',
        'default':     'log',
        'description': 'pipe node output',
        'choices':     ['screen', 'log', 'both']
    },
]


def launch_setup(context):
    return [
        Node(name=LaunchConfiguration('container'),
             package='rclcpp_components',
             executable='component_container_mt',
             output=LaunchConfiguration('output'),
             arguments=['--ros-args', '--log-level',
                        LaunchConfiguration('log_level')],
             condition=UnlessCondition(
                 LaunchConfiguration('external_container'))),
        LoadComposableNodes(
            target_container=LaunchConfiguration('container'),
            composable_node_descriptions=[
                ComposableNode(
                    name='collision_checker',
                    package='aist_collision_checker',
                    plugin='aist_collision_checker::CollisionChecker',
                    parameters=[
                        ParameterFile(LaunchConfiguration('settings_file'),
                                      allow_substs=True),
                    ],
                    remappings=[
                        ('target_frame_in', 'target_frame_org'),
                    ],
                    extra_arguments=[
                        {'use_intra_process_comms': True}
                    ]),
            ]),
    ]

def generate_launch_description():
    return LaunchDescription(declare_launch_arguments(launch_arguments) + \
                             [OpaqueFunction(function=launch_setup)])
