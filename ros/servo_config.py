"""Overlay verified Humble parameters on the installed package's defaults."""
def make_servo_config(template,arm):
    if arm not in ('left','right'):raise ValueError('Unknown arm')
    namespace='/openarm_web_servo_'+arm
    config=dict(template)
    config.update(move_group_name=arm+'_arm',planning_frame='world',
                  ee_frame_name='openarm_'+arm+'_hand_tcp',robot_link_command_frame='world',
                  is_primary_planning_scene_monitor=False,command_in_type='speed_units',
                  command_out_type='trajectory_msgs/JointTrajectory',publish_joint_positions=True,
                  publish_joint_velocities=True,publish_joint_accelerations=False,
                  publish_period=0.02,low_latency_mode=False,incoming_command_timeout=0.1,
                  num_outgoing_halt_msgs_to_publish=6,joint_topic='/joint_states',
                  cartesian_command_in_topic=namespace+'/delta_twist_cmds',
                  joint_command_in_topic=namespace+'/delta_joint_cmds',status_topic=namespace+'/status',
                  command_out_topic=namespace+'/trajectory',check_collisions=True)
    return config
