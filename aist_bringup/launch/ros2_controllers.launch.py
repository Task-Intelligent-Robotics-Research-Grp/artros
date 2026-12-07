from launch                            import LaunchDescription
from launch.actions                    import (SetLaunchConfiguration,
                                               IncludeLaunchDescription,
                                               OpaqueFunction, GroupAction,
                                               RegisterEventHandler)
from launch.conditions                 import IfCondition, UnlessCondition
from launch.event_handlers             import OnProcessExit
from launch.substitutions              import (Command, FindExecutable,
                                               LaunchConfiguration,
                                               PathJoinSubstitution)
from launch_ros.actions                import Node, PushROSNamespace
from launch_ros.substitutions          import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile
from aist_bringup.launch_common        import (declare_launch_arguments,
                                               load_config, get_device_props,
                                               instantiate_file)
from typing                            import List

launch_arguments = [
    {
        'name':        'config',
        'default':     'aist',
        'description': 'Name of the hardware configuration'
    },
    {
        'name':        'scene',
        'default':     '',
        'description': 'Name of the scene'
    },
    {
        'name':        'sim',
        'default':     'false',
        'description': 'Launch gz if true',
        'choices':     ['true', 'false', 'True', 'False']
    },
]


def get_grippers(config, name=''):
    if 'grippers' in config:
        grippers={}
        for gripper_name, gripper_config in config['grippers'].items():
            grippers |= get_grippers(gripper_config, gripper_name)
        return grippers
    return {} if name == '' else {name: config}

def launch_setup(context):
    config = load_config(context)
    sim    = LaunchConfiguration('sim').perform(context) in ('true', 'True')

    # Instatiate parameter files for arm controllers from template.
    if sim:
        for arm_name, arm_config in config.get('arms', {}).items():
            arm_props = get_device_props(arm_config['type'])
            SetLaunchConfiguration('update_rate',
                                   str(arm_props['update_rate'])) \
                                   .execute(context)
            SetLaunchConfiguration('arm_name', arm_name) \
                .execute(context)
            SetLaunchConfiguration('speed_scaling_interface_name', '""') \
                .execute(context)
            instantiate_file(context, arm_props['controllers_template'],
                             '/tmp/' + arm_name + '_controllers.yaml')

    # Setup actions executed after robot_description topic being available.
    actions = [
        GroupAction(
            actions=[
                Node(package='ros_gz_sim',
                     executable='create',
                     arguments=[
                         '-name',  LaunchConfiguration('config'),
                         '-topic', 'robot_description'
                     ],
                     output='screen'),
                IncludeLaunchDescription(
                    PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                          'launch', 'gz_sim.launch.py']),
                    launch_arguments=[
                        ('gz_args',
                         [' -r -v 4 empty.sdf', ' --physics-engine',
                          ' gz-physics-bullet-featherstone-plugin'])
                    ])
            ],
            condition=IfCondition(LaunchConfiguration('sim'))),
    ]

    # Instantiate controller configuration files for each arm.
    for arm_name, arm_config in config['arms'].items():
        active_controllers   = arm_config['active_controllers'] \
                             + arm_config.get('consistent_controllers', [])
        inactive_controllers = arm_config.get('inactive_controllers', [])
        if not sim:
            active_controllers \
                += arm_config.get('real_consistent_controllers', [])
            inactive_controllers \
                += arm_config.get('real_inactive_controllers', [])

        arm_props = get_device_props(arm_config['type'])
        actions.append(
            GroupAction(
                actions=[
                    PushROSNamespace(arm_name),
                    SetLaunchConfiguration('update_rate',
                                           str(arm_props['update_rate'])),
                    SetLaunchConfiguration('arm_name', arm_name),
                    SetLaunchConfiguration('speed_scaling_interface_name',
                                           [LaunchConfiguration('arm_name'),
                                            '_speed_scaling/speed_scaling_factor']),
                    Node(package='aist_bringup',
                         executable='append_ros2_control',
                         parameters=[
                             {'ros2_control_descriptions':
                              ParameterValue(
                                  Command([
                                      FindExecutable(name='xacro'), ' ',
                                      arm_props['ros2_control_file'],
                                      ' name:=', LaunchConfiguration('arm_name'),
                                      ' sim:=',  LaunchConfiguration('sim'),
                                  ]),
                                  value_type=str)
                              }
                         ],
                         remappings=[
                             ('robot_description_in', '/robot_description')
                         ],
                         output='screen'),
                    Node(package='controller_manager',
                         executable='ros2_control_node',
                         parameters=[
                             ParameterFile(arm_props['controllers_template'],
                                           allow_substs=True),
                         ],
                         remappings=[
                             ('joint_states', '/joint_states'),
                             ('force_torque_sensor_broadcaster/wrench_filtered',
                              'ft_sensor_wrench'),
                             ('motion_control_handle/target_frame',
                              'target_frame'),

                             # cartesian_compliance_controller
                             ('cartesian_compliance_controller/ft_sensor_wrench',
                              'ft_sensor_wrench'),
                             ('cartesian_compliance_controller/target_frame',
                              'target_frame'),
                             ('cartesian_compliance_controller/target_wrench',
                              'target_wrench'),
                             ('cartesian_compliance_controller/current_pose',
                              'current_pose'),

                             # cartesian_force_controller
                             ('cartesian_force_controller/ft_sensor_wrench',
                              'ft_sensor_wrench'),
                             ('cartesian_force_controller/target_wrench',
                              'target_wrench'),
                             ('cartesian_force_controller/current_pose',
                              'current_pose'),

                             # cartesian_motion_controller
                             ('cartesian_motion_controller/target_frame',
                              'target_frame'),
                             ('cartesian_motion_controller/current_pose',
                              'current_pose'),
                         ],
                         output='screen',
                         condition=UnlessCondition(
                             LaunchConfiguration('sim'))),
                    Node(name='active_controllers_spawner',
                         package='controller_manager',
                         executable='spawner',
                         arguments=active_controllers,
                         output='screen'),
                ] + ([
                    Node(name='inactive_controllers_spawner',
                         package='controller_manager',
                         executable='spawner',
                         arguments=['--inactive'] + inactive_controllers,
                         output='screen')
                ] if len(inactive_controllers) > 0 else [])))

    # Instantiate controller configuration files for each gripper.
    gripper_controllers = []
    for gripper_name, gripper_config in get_grippers(config).items():
        gripper_props = get_device_props(gripper_config['type'])
        if gripper_props is not None:
            template = gripper_props.get('gz_controllers_template') if sim \
                       else gripper_props.get('controllers_template')
            if template is not None:
                SetLaunchConfiguration('gripper_name',
                                       gripper_name).execute(context)
                instantiate_file(context, template,
                                 '/tmp/' + gripper_name + '_controllers.yaml')
                gripper_controllers.append(gripper_name + '_controller')

    if len(gripper_controllers) > 0:
        actions.append(
            Node(name='gripper_controllers_spawner',
                 package='controller_manager',
                 executable='spawner',
                 arguments=['joint_state_broadcaster'] + gripper_controllers))

    # Create robot description from URDF.
    robot_description = ParameterValue(
                            Command([FindExecutable(name='xacro'),
                                     ' ',
                                     PathJoinSubstitution(
                                         [FindPackageShare('aist_description'),
                                          'scenes', 'urdf',
                                          [LaunchConfiguration('config'),
                                           '_base_scene.urdf.xacro']]),
                                     ' scene:=', LaunchConfiguration('scene'),
                                     ' sim:=',   LaunchConfiguration('sim')]),
                            value_type=str)
    wait_for_robot_description = Node(package='aist_bringup',
                                      executable='wait_for_robot_description',
                                      output='screen')
    return [
        Node(package='robot_state_publisher',
             executable='robot_state_publisher',
             parameters=[
                 {'use_sim_time':      LaunchConfiguration('sim'),
                  'robot_description': robot_description}
             ],
             output='screen'),
        wait_for_robot_description,
        RegisterEventHandler(
            OnProcessExit(target_action=wait_for_robot_description,
                          on_exit=actions)),
    ]

def generate_launch_description():
    return LaunchDescription(declare_launch_arguments(launch_arguments) + \
                             [OpaqueFunction(function=launch_setup)])
