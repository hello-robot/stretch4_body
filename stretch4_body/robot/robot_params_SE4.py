#Robot parameters for Stretch 4

# ######################### USER PARAMS ##################################################
#Template for the generated file: stretch_user_params.yaml
user_params_header='#User parameters\n' \
                   '#You can override nominal settings here\n' \
                   '#USE WITH CAUTION. IT IS POSSIBLE TO CAUSE UNSAFE BEHAVIOR OF THE ROBOT \n'

user_params_template={
    'robot': {'NA': 0}} #Include this just as an example

# ###################### CONFIGURATION PARAMS #####################################################
#Template for the generated file: stretch_configuration_params.yaml
#Configuration parameters may have variation across the fleet of  robots
configuration_params_header='#Parameters that are specific to this robot\n' \
                            '#Do not edit, instead edit stretch_user_params.yaml\n'

configuration_params_template={
    'hello-motor-arm':{'serial_no': 'NA'},
    'hello-motor-lift':{'serial_no': 'NA'},
    'hello-motor-omni-0':{'serial_no': 'NA'},
    'hello-motor-omni-1':{'serial_no': 'NA'},
    'hello-motor-omni-2': {'serial_no': 'NA'},
    'power-periph':{
         'firebase':{
           'url': "NA",
           'api_key': "NA",
           'user_email': "NA",
           'user_password': "NA",
           'network_ssid': "NA",
           'network_password': "NA"}},
    'robot':{
        'batch_name': 'NA',
        'serial_no': 'NA',
        'model_name':'SE4'}}

# ###################### NOMINAL PARAMS #####################################################
#Parameters that are common across the SE4 fleet



# ######## EOA Joints ######
# We use a modular design of dictionaries so that different parameter sets
# can be easily managed depending on the configuation of the end-of-arm
# Eg, which joints and tools and versions of hardware are present


SE4_wrist_yaw_DW4={
    'eeprom_cfg': {
        'temperature_limit': 72,
        'max_voltage_limit': 29,
        'min_voltage_limit': 11,
        'pid': [32,32,0],
        'return_delay_time': 0,
        'angular_resolution': 1.0,
        'phase': 61, #61 for multi-turn, 45 for normal
        'max_pos_limit': 0,#0 for multi-turn, 4095 for normal
        'min_pos_limit': 0,
        'max_load_limit_pct': 48.0,
        'overload_safe': 25.0,
        'overload_time_ms': 1000,
        'overload_thresh': 48.0,
        'overcurrent': 150,
        'overcurrent_time_ms': 200,
        'protection_torque': 20,
        'overload_protection_time': 200,
        'enable_protection_overload':0,
        'enable_protection_current':1,
        'enable_protection_temp':1,
        'enable_protection_sensor':0,
        'enable_protection_voltage':0
    },
    'motion': {
        # Predefined motion profiles (vel: rad/s, accel: rad/s^2)
        'default': {'accel': 7.0, 'vel': 7.0},
        'fast': {'accel': 9.0, 'vel': 9.0},
        'max': {'accel': 12.0, 'vel': 12.0},
        'slow': {'accel': 4.0, 'vel': 4.0},
        'vel_brakezone_factor': 1,
        'vel_is_moving_thresh': 0.01
    },
        'id': 20,
        'set_safe_velocity':1,
        'req_calibration': 1,
        'gr': 2.0,
        'usb_name': '/dev/hello-feetech-wrist',
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'range_pad_deg': [ 0.0, 0.0 ],
        'range_deg': [-65, 245],
        'homing_offset_bias_t': -133,
        'homing_to_neg_limit': 1,
        'homing_pwm': -200,
        'flip_encoder_polarity': 1,
        # Stall detection limits. Tune these for force-sensitive tasks.
        'stall_backoff': 0.017,
        'stall_max_effort': 20.0,
        'stall_max_time': 1.0,
        'stall_min_vel': 0.1,
        'disable_torque_on_runstop': 1,
        'enable_torque_after_runstop':1,
        'enable_runstop':1}

SE4_stretch_gripper_DW4={

    'gripper_conversion': {
        'finger_length_m': 0.18205,# Straight length from `gripper_finger_right_link.STL`, ignoring the bend in the metal
        'aperture_open_m': 0.150,  # Measured by hand, from fingertip to fingertip
        'aperture_closed_m': 0.0
    },
    'eeprom_cfg': {
        'temperature_limit': 72,
        'max_voltage_limit': 29,
        'min_voltage_limit': 11,
        'pid': [32,32,0],
        'return_delay_time': 0,
        'angular_resolution': 1.0,
        'phase': 61, #61 for multi-turn, 45 for normal
        'max_pos_limit': 0,#0 for multi-turn, 4095 for normal
        'min_pos_limit': 0,
        'max_load_limit_pct': 48.0,
        'overload_safe': 25.0,
        'overload_time_ms': 1000,
        'overload_thresh': 48.0,
        'overcurrent': 150,
        'overcurrent_time_ms': 200,
        'protection_torque': 20,
        'overload_protection_time': 200,
        'enable_protection_overload':0,
        'enable_protection_current':1,
        'enable_protection_temp':1,
        'enable_protection_sensor':0,
        'enable_protection_voltage':0
    },
    'motion': {
        # Predefined motion profiles (vel: rad/s, accel: rad/s^2)
        'default': {'accel': 6.0, 'vel': 6.0},
        'fast': {'accel': 6.0, 'vel': 6.0},
        'max': {'accel': 6.0, 'vel': 6.0},
        'slow': {'accel': 4.0, 'vel': 1.0},
        'vel_brakezone_factor': 1,
        'vel_is_moving_thresh': 0.01
    },
        'id': 23,
        'set_safe_velocity': 1,
        'req_calibration': 1,
        'gr': 1.0,
        'usb_name': '/dev/hello-feetech-wrist',
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'range_pad_deg': [ 0.0, 0.0 ],
        'range_deg': [-100,300],
        'homing_offset_bias_t': 0,  
        'homing_to_neg_limit': 1,
        'homing_pwm': 150,
        'flip_encoder_polarity': 0,
        'stall_backoff': 0.017,
        'stall_max_effort': 20.0,
        'stall_max_time': 1.0,
        'stall_min_vel': 0.1,
        'disable_torque_on_runstop': 0,
        'enable_torque_after_runstop': 1,
        'enable_runstop':1}

SE4_stretch_gripper_DW4_v2={
    'gripper_conversion': {
        'finger_length_m': 0.18205,# Straight length from `gripper_finger_right_link.STL`, ignoring the bend in the metal
        'aperture_open_m': 0.150,  # Measured by hand, from fingertip to fingertip
        'aperture_closed_m': 0.0
    },
    'eeprom_cfg': {
        'temperature_limit': 72,
        'max_voltage_limit': 29,
        'min_voltage_limit': 11,
        'pid': [32,32,0],
        'return_delay_time': 0,
        'angular_resolution': 1.0,
        'phase': 61, #61 for multi-turn, 45 for normal
        'max_pos_limit': 0,#0 for multi-turn, 4095 for normal
        'min_pos_limit': 0,
        'max_load_limit_pct': 48.0,
        'overload_safe': 25.0,
        'overload_time_ms': 1000,
        'overload_thresh': 48.0,
        'overcurrent': 150,
        'overcurrent_time_ms': 200,
        'protection_torque': 20,
        'overload_protection_time': 200,
        'enable_protection_overload':0,
        'enable_protection_current':1,
        'enable_protection_temp':1,
        'enable_protection_sensor':0,
        'enable_protection_voltage':0
    },
    'motion': {
        # Predefined motion profiles (vel: rad/s, accel: rad/s^2)
        'default': {'accel': 6.0, 'vel': 6.0},
        'fast': {'accel': 6.0, 'vel': 6.0},
        'max': {'accel': 6.0, 'vel': 6.0},
        'slow': {'accel': 4.0, 'vel': 1.0},
        'vel_brakezone_factor': 1,
        'vel_is_moving_thresh': 0.01
    },
        'id': 26,
        'set_safe_velocity': 1,
        'req_calibration': 1,
        'gr': 1.0,
        'usb_name': '/dev/hello-feetech-wrist',
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'range_pad_deg': [ 0.0, 0.0 ],
        'range_deg': [-32,338],
        'homing_offset_bias_t': 0,  
        'homing_to_neg_limit': 1,
        'homing_pwm': 150,
        'flip_encoder_polarity': 0,
        'stall_backoff': 0.017,
        'stall_max_effort': 20.0,
        'stall_max_time': 1.0,
        'stall_min_vel': 0.1,
        'disable_torque_on_runstop': 0,
        'enable_torque_after_runstop': 1,
        'enable_runstop':1}

SE4_parallel_gripper_DW4={
    'eeprom_cfg': {
        'temperature_limit': 72,
        'max_voltage_limit': 29,
        'min_voltage_limit': 11,
        'pid': [32,32,0],
        'return_delay_time': 0,
        'angular_resolution': 1.0,
        'phase': 61,#61, #61 for multi-turn, 45 for normal
        'max_pos_limit': 0,#0 for multi-turn, 4095 for normal
        'min_pos_limit': 0,
        'max_load_limit_pct': 48.0,
        'overload_safe': 25.0,
        'overload_time_ms': 1000,
        'overload_thresh': 48.0,
        'overcurrent': 150,
        'overcurrent_time_ms': 200,
        'protection_torque': 20,
        'overload_protection_time': 200,
        'enable_protection_overload':0,
        'enable_protection_current':1,
        'enable_protection_temp':1,
        'enable_protection_sensor':0,
        'enable_protection_voltage':0
    },
    'motion': {
        # Predefined motion profiles (vel: rad/s, accel: rad/s^2)
        'default': {'accel': 6.0, 'vel': 6.0},
        'fast': {'accel': 6.0, 'vel': 6.0},
        'max': {'accel': 6.0, 'vel': 6.0},
        'slow': {'accel': 4.0, 'vel': 1.0},
        'vel_brakezone_factor': 1,
        'vel_is_moving_thresh': 0.01
    },
        'id': 24,
        'set_safe_velocity': 1,
        'req_calibration': 1,
        'gr': 1.0,
        'usb_name': '/dev/hello-feetech-wrist',
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'range_pad_deg': [ 0.0, 0.0 ],
        'range_mm':77.0,
        'range_deg': [0,116.5],
        'homing_offset_bias_t': 0,      
        'homing_to_neg_limit': 1,
        'homing_pwm': -150,
        'flip_encoder_polarity': 1,
        'kL':30.25,#mm
        'kR':22.0,#mm
        'kT0':44.0,#deg
        'kX0': 10.5, #mm
        'stall_backoff': 0.017,
        'stall_max_effort': 20.0,
        'stall_max_time': 1.0,
        'stall_min_vel': 0.1,
        'contact_guard': {
            # Detect contact while closing and hold a virtual goal just past it.
            'enabled': 1,
            'contact_mA': 200.0,  # Current while closing that means contact
            'contact_s': 0.06,  # sustained this long
            'squeeze_rad': 0.1},  # Virtual goal past contact
        'disable_torque_on_runstop': 0,
        'enable_torque_after_runstop': 1,
        'enable_runstop':1}

# Baseline parameters for a user tool's own servo on the wrist bus, referenced by
# 'device_params' on the devices entry the loader synthesizes for each user tool. Holds the bus
# and protection settings that do not vary between tools. The keys in
# SE4_eoa_tool_servo_required_DW4 are deliberately absent: they describe a specific piece of
# hardware's travel, homing direction and force limits, so a tool states them itself.
SE4_eoa_tool_servo_DW4={
    'eeprom_cfg': {
        'temperature_limit': 72,
        'max_voltage_limit': 29,
        'min_voltage_limit': 11,
        'pid': [32,32,0],
        'return_delay_time': 0,
        'angular_resolution': 1.0,
        'phase': 61, #61 for multi-turn, 45 for normal
        'max_pos_limit': 0,#0 for multi-turn, 4095 for normal
        'min_pos_limit': 0,
        'overload_time_ms': 1000,
        'overcurrent': 150,
        'overcurrent_time_ms': 200,
        'protection_torque': 20,
        'overload_protection_time': 200,
        'enable_protection_current':1,
        'enable_protection_temp':1,
        'enable_protection_sensor':0,
        'enable_protection_voltage':0
    },
    'motion': {
        # Predefined motion profiles (vel: rad/s, accel: rad/s^2)
        'default': {'accel': 6.0, 'vel': 6.0},
        'fast': {'accel': 6.0, 'vel': 6.0},
        'max': {'accel': 6.0, 'vel': 6.0},
        'slow': {'accel': 4.0, 'vel': 1.0},
        'vel_brakezone_factor': 1,
        'vel_is_moving_thresh': 0.01
    },
        'set_safe_velocity': 1,
        'req_calibration': 1,
        'gr': 1.0,
        'usb_name': '/dev/hello-feetech-wrist',
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'range_pad_deg': [ 0.0, 0.0 ],
        'homing_offset_bias_t': 0,
        'stall_backoff': 0.017,
        'stall_max_effort': 20.0,
        'stall_max_time': 1.0,
        'stall_min_vel': 0.1,
        'disable_torque_on_runstop': 0,
        'enable_torque_after_runstop': 1,
        'enable_runstop':1}

# Servo parameters every user tool states in its own tool_params.yaml. Each describes the
# physical hardware -- its travel, which way it homes, and how hard it may pull -- so a default
# would be a guess that drives an unfamiliar servo into a hardstop or lets it overload.
SE4_eoa_tool_servo_required_DW4=(
    'id',
    'range_deg',
    'homing_pwm',
    'homing_to_neg_limit',
    'flip_encoder_polarity',
)

SE4_wrist_pitch_DW4={
    'eeprom_cfg': {
        'temperature_limit': 72,
        'max_voltage_limit': 29,
        'min_voltage_limit': 11,
        'pid': [32,32,0],
        'return_delay_time': 0,
        'angular_resolution': 1.0,
        'phase': 61, #61 for multi-turn, 45 for normal
        'max_pos_limit': 0,#0 for multi-turn, 4095 for normal
        'min_pos_limit': 0,
        'max_load_limit_pct': 48.0,
        'overload_safe': 25.0,
        'overload_time_ms': 1000,
        'overload_thresh': 48.0,
        'overcurrent': 150,
        'overcurrent_time_ms': 200,
        'protection_torque': 20,
        'overload_protection_time': 200,
        'enable_protection_overload':0,
        'enable_protection_current':1,
        'enable_protection_temp':1,
        'enable_protection_sensor':0,
        'enable_protection_voltage':0
    },
    'motion': {
        # Predefined motion profiles (vel: rad/s, accel: rad/s^2)
        'default': {'accel': 7.0, 'vel': 7.0},
        'fast': {'accel': 9.0, 'vel': 9.0},
        'max': {'accel': 12.0, 'vel': 12.0},
        'slow': {'accel': 4.0, 'vel': 4.0},
        'vel_brakezone_factor': 1,
        'vel_is_moving_thresh': 0.01
    },
    'id': 21,
    'set_safe_velocity': 1,
    'req_calibration': 1,
    'gr': 2.0,
    'usb_name': '/dev/hello-feetech-wrist',
    'retry_on_comm_failure': 1,
    'baud': 1000000,
    'range_pad_deg': [1.0, 1.0],
    'range_deg': [-65, 245],
    'homing_offset_bias_t': -160,          
    'homing_to_neg_limit': 1,
    'homing_pwm': -200,
    'flip_encoder_polarity': 1,
    'stall_backoff': 0.017,
    'stall_max_effort': 20.0,
    'stall_max_time': 1.0,
    'stall_min_vel': 0.1,
    'disable_torque_on_runstop': 1,
    'enable_torque_after_runstop': 1,
    'enable_runstop':1}

SE4_wrist_roll_DW4={
    'eeprom_cfg': {
        'temperature_limit': 72,
        'max_voltage_limit': 29,
        'min_voltage_limit': 11,
        'pid': [32,32,0],
        'return_delay_time': 0,
        'angular_resolution': 1.0,
        'phase': 61, #61 for multi-turn, 45 for normal
        'max_pos_limit': 0,#0 for multi-turn, 4095 for normal
        'min_pos_limit': 0,
        'max_load_limit_pct': 48.0,
        'overload_safe': 25.0,
        'overload_time_ms': 1000,
        'overload_thresh': 48.0,
        'overcurrent': 150,
        'overcurrent_time_ms': 200,
        'protection_torque': 20,
        'overload_protection_time': 200,
        'enable_protection_overload':0,
        'enable_protection_current':1,
        'enable_protection_temp':1,
        'enable_protection_sensor':0,
        'enable_protection_voltage':0
    },
    'motion': {
        # Predefined motion profiles (vel: rad/s, accel: rad/s^2)
        'default': {'accel': 7.0, 'vel': 7.0},
        'fast': {'accel': 9.0, 'vel': 9.0},
        'max': {'accel': 12.0, 'vel': 12.0},
        'slow': {'accel': 4.0, 'vel': 4.0},
        'vel_brakezone_factor': 1,
        'vel_is_moving_thresh': 0.01
    },
    'id': 22,
    'set_safe_velocity': 1,
    'req_calibration': 1,
    'gr': 2.0,
    'usb_name': '/dev/hello-feetech-wrist',
    'retry_on_comm_failure': 1,
    'baud': 1000000,
    'range_pad_deg': [1.0, 1.0],
    'range_deg': [-65,245],
    'homing_offset_bias_t': 100,
    'homing_to_neg_limit': 1,
    'homing_pwm': 200,
    'flip_encoder_polarity': 0,
    'stall_backoff': 0.017,
    'stall_max_effort': 20.0,
    'stall_max_time': 1.0,
    'stall_min_vel': 0.1,
    'disable_torque_on_runstop': 1,
    'enable_torque_after_runstop': 1,
    'enable_runstop':1}


# ######### EndOfArm Defn ##############
"""
Define the EndOfArm DynamixelXChain parameters
Point to which joint devices & parameters to load for the chain
"""

SE4_eoa_wrist_dw4_tool_nil={
        'py_class_name': 'EOA_Wrist_DW4_Tool_NIL',
        'py_module_name': 'stretch4_body.subsystem.end_of_arm.end_of_arm_tools',
        'use_group_sync_read': 0,
        'use_group_sync_write':0,
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'i_feedforward_payload':0.0,
        #'dxl_latency_timer': 64,
        'wrist': 'eoaw_dw4',
        'tool': 'eoat_nil',
        'stow': {
            'arm': 0.0,
            'lift': 0.15,
            'wrist_pitch': 0.0,
            'wrist_roll': 0.0,
            'wrist_yaw': 3.14,
        },

        'devices': {
            'wrist_pitch': {
                'py_class_name': 'WristPitch',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_pitch',
                'device_params': 'SE4_wrist_pitch_DW4'
            },
            'wrist_roll': {
                'py_class_name': 'WristRoll',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_roll',
                'device_params': 'SE4_wrist_roll_DW4'
            },
            'wrist_yaw': {
                'py_class_name': 'WristYaw',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_yaw',
                'device_params': 'SE4_wrist_yaw_DW4'
            }
            }
            }


# Keys a tool_params.yaml states about the tool itself rather than about its servo. The loader
# routes every other top-level key into the tool's synthesized 'devices' entry, so a servo
# parameter the baseline does not mention still reaches the servo.
SE4_eoa_tool_level_keys=frozenset(SE4_eoa_wrist_dw4_tool_nil) | frozenset({
    'client_class_name', 'client_module_name',
    'metadata_class_name', 'metadata_module_name',
    'driver_class_name', 'driver_module_name',
    'homing', 'collision_mgmt', 'self_collision_mujoco', 'pose_models',
    'tool_joints', 'tool_links', 'actuator_command_range', 'aperture_range',
    'urdf_to_actuator_scale', 'position_tolerance', 'primary_joint',
    'i_feedforward_payload', 'wrist', 'tool', 'dxl_latency_timer',
})

SE4_eoa_wrist_dw4_tool_sg4={
        'py_class_name': 'EOA_Wrist_DW4_Tool_SG4',
        'py_module_name': 'stretch4_body.subsystem.end_of_arm.end_of_arm_tools',
        'use_group_sync_read': 0, #1
        'use_group_sync_write':0, #1
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'i_feedforward_payload':0.3,
        #'dxl_latency_timer': 64,
        'wrist': 'eoaw_dw4',
        'tool': 'eoat_sg4',
        'stow': {
            'arm': 0.0,
            'lift': 0.15,
            'wrist_pitch': 0.0,
            'wrist_roll': 0.0,
            'wrist_yaw': 3.14,
            'stretch_gripper': 0
        },

        'devices': {
            'wrist_pitch': {
                'py_class_name': 'WristPitch',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_pitch',
                'device_params': 'SE4_wrist_pitch_DW4'
            },
            'wrist_roll': {
                'py_class_name': 'WristRoll',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_roll',
                'device_params': 'SE4_wrist_roll_DW4'
            },
            'wrist_yaw': {
                'py_class_name': 'WristYaw',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_yaw',
                'device_params': 'SE4_wrist_yaw_DW4'
            },
            'stretch_gripper': {
                'py_class_name': 'StretchGripper4',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.stretch_gripper',
                'device_params': 'SE4_stretch_gripper_DW4'
            }
            }
        }

SE4_eoa_wrist_dw4_tool_sg4_v2={
        'py_class_name': 'EOA_Wrist_DW4_Tool_SG4',
        'py_module_name': 'stretch4_body.subsystem.end_of_arm.end_of_arm_tools',
        'use_group_sync_read': 0, #1
        'use_group_sync_write':0, #1
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'i_feedforward_payload':0.3,
        #'dxl_latency_timer': 64,
        'wrist': 'eoaw_dw4',
        'tool': 'eoat_sg4',
        'stow': {
            'arm': 0.0,
            'lift': 0.15,
            'wrist_pitch': 0.0,
            'wrist_roll': 0.0,
            'wrist_yaw': 3.14,
            'stretch_gripper': 0
        },

        'devices': {
            'wrist_pitch': {
                'py_class_name': 'WristPitch',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_pitch',
                'device_params': 'SE4_wrist_pitch_DW4'
            },
            'wrist_roll': {
                'py_class_name': 'WristRoll',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_roll',
                'device_params': 'SE4_wrist_roll_DW4'
            },
            'wrist_yaw': {
                'py_class_name': 'WristYaw',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_yaw',
                'device_params': 'SE4_wrist_yaw_DW4'
            },
            'stretch_gripper': {
                'py_class_name': 'StretchGripper4',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.stretch_gripper',
                'device_params': 'SE4_stretch_gripper_DW4_v2'
            }
            }
        }

SE4_eoa_wrist_dw4_tool_pg4={
        'py_class_name': 'EOA_Wrist_DW4_Tool_PG4',
        'py_module_name': 'stretch4_body.subsystem.end_of_arm.end_of_arm_tools',
        'use_group_sync_read': 0, #1
        'use_group_sync_write':0, #1
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'i_feedforward_payload':0.3,
        #'dxl_latency_timer': 64,
        'wrist': 'eoaw_dw4',
        'tool': 'eoat_pg4',
        'homing': {
            'parallel_gripper': 0.04, #Aperture (m) the gripper opens to after homing
        },
        'stow': {
            'arm': 0.0,
            'lift': 0.15,
            'wrist_pitch': 0.0,
            'wrist_roll': 0.0,
            'wrist_yaw': 3.14,
            'parallel_gripper': 0
        },
        'collision_mgmt': {
            'k_brake_distance': {'wrist_pitch': 0.25, 'wrist_yaw': 0.25, 'wrist_roll': 0.25},
            'collision_pairs': {
                'wrist_pitch_link_TO_base_link': {'link_pts': 'wrist_pitch_link', 'link_cube': 'base_link','detect_as': 'pts'},
                'wrist_yaw_bottom_link_TO_base_link': {'link_pts': 'wrist_yaw_bottom_link', 'link_cube': 'base_link','detect_as': 'pts'}},
            'joints': {'lift': [{'motion_dir': 'neg', 'collision_pair': 'wrist_pitch_link_TO_base_link'},
                                {'motion_dir': 'neg', 'collision_pair': 'wrist_yaw_bottom_link_TO_base_link'}]}},

        'devices': {
            'wrist_pitch': {
                'py_class_name': 'WristPitch',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_pitch',
                'device_params': 'SE4_wrist_pitch_DW4'
            },
            'wrist_roll': {
                'py_class_name': 'WristRoll',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_roll',
                'device_params': 'SE4_wrist_roll_DW4'
            },
            'wrist_yaw': {
                'py_class_name': 'WristYaw',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_yaw',
                'device_params': 'SE4_wrist_yaw_DW4'
            },
            'parallel_gripper': {
                'py_class_name': 'ParallelGripper',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.parallel_gripper',
                'device_params': 'SE4_parallel_gripper_DW4'
            }
            }
        }

SE4_eoa_wrist_dw4_tool_tablet={
        'py_class_name': 'EOA_Wrist_DW4_Tool_Tablet',
        'py_module_name': 'stretch4_body.subsystem.end_of_arm.end_of_arm_tools',
        'use_group_sync_read': 0,
        'use_group_sync_write':0,
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'i_feedforward_payload':0.3,
        #'dxl_latency_timer': 64,
        'wrist': 'eoaw_dw4',
        'tool': 'eoat_tablet',
        'stow': {
            'arm': 0.007,
            'lift': 0.258,
            'wrist_pitch': 1.5961,
            'wrist_roll': 3.9224,
            'wrist_yaw': 4.2177,
            'lift_prestow': 0.5,
        },
        'homing': {
            'wrist_roll': -0.4, #Roll held here while pitch homes so the tablet clears the robot
        },
        'devices': {
            'wrist_pitch': {
                'py_class_name': 'WristPitch',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_pitch',
                'device_params': 'SE4_wrist_pitch_DW4'
            },
            'wrist_roll': {
                'py_class_name': 'WristRoll',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_roll',
                'device_params': 'SE4_wrist_roll_DW4'
            },
            'wrist_yaw': {
                'py_class_name': 'WristYaw',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_yaw',
                'device_params': 'SE4_wrist_yaw_DW4'
            }
            }
            }


SE4_eoa_wrist_dw4_tool_calibration={
        'py_class_name': 'EOA_Wrist_DW4_Tool_Calibration',
        'py_module_name': 'stretch4_body.subsystem.end_of_arm.end_of_arm_tools',
        'use_group_sync_read': 0,
        'use_group_sync_write':0,
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'i_feedforward_payload':0.2,
        #'dxl_latency_timer': 64,
        'wrist': 'eoaw_dw4',
        'tool': 'eoat_calibration',
        'stow': {
            'arm': 0.0,
            'lift': 0.30,
            'wrist_pitch': -0.883,
            'wrist_roll': 0.123,
            'wrist_yaw': 3.633,
        },
        'devices': {
            'wrist_pitch': {
                'py_class_name': 'WristPitch',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_pitch',
                'device_params': 'SE4_wrist_pitch_DW4'
            },
            'wrist_roll': {
                'py_class_name': 'WristRoll',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_roll',
                'device_params': 'SE4_wrist_roll_DW4'
            },
            'wrist_yaw': {
                'py_class_name': 'WristYaw',
                'py_module_name': 'stretch4_body.subsystem.end_of_arm.wrist_yaw',
                'device_params': 'SE4_wrist_yaw_DW4'
            }
            }
            }

# ###################################33
# Baseline Nominal Params
nominal_params={
    # #################################
    #Each EOA will get expanded at runtime into its full parameter dictionary
    # Eg, supported_eoa.tool_none --> adds the wrist_yaw param dict to nominal_params
    # Add all formally supported EOA to this list
    'supported_eoa': [
        'eoa_wrist_dw4_tool_nil',
        'eoa_wrist_dw4_tool_sg4',
        'eoa_wrist_dw4_tool_sg4_v2',
        'eoa_wrist_dw4_tool_pg4',
        'eoa_wrist_dw4_tool_tablet',
        'eoa_wrist_dw4_tool_calibration'
    ],
    'supported_eoa_metadata': {
        'eoa_wrist_dw4_tool_nil': {
            'name': 'No Tool',
            'description': 'No tool attached to the robot.'
        },
        'eoa_wrist_dw4_tool_sg4': {
            'name': 'Stretch Gripper',
            'description': 'The standard Stretch 4 compliant gripper.'
        },
        'eoa_wrist_dw4_tool_sg4_v2': {
            'name': 'Stretch Gripper v2',
            'description': 'Version 2 of the Stretch 4 compliant gripper.'
        },
        'eoa_wrist_dw4_tool_pg4': {
            'name': 'Parallel Jaw Gripper',
            'description': 'A parallel jaw gripper for the Stretch 4.'
        },
        'eoa_wrist_dw4_tool_tablet': {
            'name': 'Tablet Holder',
            'description': 'A holder for a tablet device.'
        },
        'eoa_wrist_dw4_tool_calibration': {
            'name': 'Calibration Tool',
            'description': 'A tool for calibrating the robot\'s head sensors.'
        }
    },
    'eoa_wrist_dw4_tool_nil': SE4_eoa_wrist_dw4_tool_nil,
    'eoa_wrist_dw4_tool_sg4': SE4_eoa_wrist_dw4_tool_sg4,
    'eoa_wrist_dw4_tool_sg4_v2': SE4_eoa_wrist_dw4_tool_sg4_v2,
    'eoa_wrist_dw4_tool_pg4': SE4_eoa_wrist_dw4_tool_pg4,
    'eoa_wrist_dw4_tool_tablet': SE4_eoa_wrist_dw4_tool_tablet,
    'eoa_wrist_dw4_tool_calibration': SE4_eoa_wrist_dw4_tool_calibration,
    'line_sensor_loop':{
        'loop_rate_Hz': 250, #Run fast as polling serial, 6 ch, 30hz
        'scheduling': {'cpus': 'p', 'rt_priority': 5}, #see stretch4_body/core/scheduling.py
        'flip_range_ordering':True,
        'sensor_names': ['sensor_0', 'sensor_1', 'sensor_2', 'sensor_3', 'sensor_4', 'sensor_5'], #CW from robot forward
        'bus_sensor_map': [ [ 1, 0 ],[ 3, 2 ],[ 5, 4 ] ], #Remap if cables plugged in differently
        
        'line_sensor_geometry':{
            'pixart_report_num': 320, #Num range samples per sensors
            'sensor_horizontal_fov_degrees': 103.0,
            'sensor_vertical_fov_degrees': 84.0,
            'sensor_height_above_floor_mm':79.24, #?? Height of the  sensor above the floor, per CAD
            'sensor_pitch_diameter_mm': 378.28, #??Per quentin/cad
            'emitter_height_above_floor_mm':100.67, # Height of the emitter above the floor, per CAD
            'emitter_horizontal_fov_degrees': 110.5,
            'emitter_pitch_diameter_mm': 404.04, #Per quentin/cad
            'sensor_angle_down_deg': 26.0, #Angle of the sensor below the horizontal.
            'sensor_angles_deg':[10.18, 39.64, 80.36, 39.64, 80.36, 39.64], #How arranged on base, CW from robot forward
            'sensor_normals_deg':[0.0, 60.0, 120.0, 180.0, 240.0, 300.0], #How arranged on base, CW from robot forward
        },
        'line_sensor_cost_map':{
            'base_radius_mm': 170.0,
            'inflation_mm': 20.0
        },
        'line_sensor_cluster_tracker':{
             'match_thresh_m': 0.1,
             'max_age_s': 1.0,
             'thresh_cliff_mm': 10,
             'thresh_obstacle_mm': 10,
             'cluster_eps': 0.03,
             'cluster_min_points': 10,
             'min_width': 0.01
        }
    },
    'end_of_arm_loop': {
        'loop_rate_Hz': 50,
        'scheduling': {'cpus': 'p', 'rt_priority': 5} #see stretch4_body/core/scheduling.py
    },
    'omnibase': {
        'forward_dir': 'calder',
        'gr': 6,
        'use_vel_traj': 1,
        'motion': {
            # Base motion profiles. w_r: rotation (rad/s), xy_m: translation (m/s)
            'default': {
                'accel_w_r': 2.0,
                'vel_w_r': 2.0,
                'accel_xy_m': 0.25,
                'vel_xy_m': 0.3},
            'fast': {
                'accel_w_r': 3.0,
                'vel_w_r': 3.0,
                'accel_xy_m': 0.4,
                'vel_xy_m': 0.4},
            'max': {
                'accel_w_r': 4.0,
                'vel_w_r': 4.0,
                'accel_xy_m': 0.5,
                'vel_xy_m': 0.6},
            'slow': {
                'accel_w_r': 1.0,
                'vel_w_r': 1.0,
                'accel_xy_m': 0.1,
                'vel_xy_m': 0.1}},
        'sentry_fast_motion_allowed_on_stow':{
            # Safety limits applied when the robot is NOT in a compact stow position
            'limit_accel_m': 0.15,
            'limit_vel_m': 0.1,
            'max_arm_extension_m': 0.03,
            'max_lift_height_m': 0.3,
            'min_wrist_yaw_rad': 2.54},
        'wheel_diameter_m': 0.200, #Per quentin/cad
        'base_radius_m': 0.174,  # Per quentin/cad, to centerline of wheel
        # Flag to enable/disable collision detection (stops movement on unexpected effort)
        'enable_guarded_mode': 1},
    'arm':{
        'usb_name': '/dev/hello-motor-arm',
        'use_vel_traj': 1,
        'chain_pitch': .009525,
        'chain_sprocket_teeth': 15,
        'gr_spur': 2.33333,
        'i_feedforward': 0,
        'calibration_range_bounds':[0.547, 0.558],
        # Absolute hardstop limits. Tune carefully to prevent physical damage.
        'range_m': [0.0, 0.55],#0.555], clipp last 5mm to protect hardstops
        # Homing procedure settings. contact_sensitivity adjusts how hard the arm hits the hardstop.
        'homing': {'contact_sensitivity': 0.3, 'end_pos': 0.1, 'v_m': 0.2, 'a_m': 0.3, 'to_positive_stop': False,'safety_hold':1,'safety_stiffness':1.0},
        'motion':{
            # Predefined motion profiles (m/s, m/s^2)
            'default':{
                'accel_m': 0.4,
                'vel_m': 0.4},
            'fast':{
                'accel_m': 0.6,
                'vel_m': 0.6},
            'max':{
                'accel_m': 0.7,
                'vel_m': 0.7},
            'slow':{
                'accel_m': 0.1,
                'vel_m': 0.1},
                'vel_brakezone_factor': 0.03},
                'set_safe_velocity': 1},
    'fee_comm_errors': {
        'warn_every_s': 1.0,
        'warn_above_rate': 0.1,
        'verbose': 0},
    'end_of_arm':{
        'usb_name': '/dev/hello-feetech-wrist',
        'devices':{},
        'use_group_sync_read': 0,
        'use_group_sync_write':0,
        'retry_on_comm_failure': 1,
        'baud': 1000000,
        'dxl_latency_timer': 64,
        'ros': {'joints': []}
        },
    'hello-motor-omni-2': {
        'gains': {
            'drv8262_min_vref':25, #76: 10, 56: 25
            'effort_LPF': 2.0,
            'enable_guarded_mode': 0,
            'enable_runstop': 1,
            'enable_sync_mode': 1,
            'enable_vel_watchdog': 1,
            'flip_effort_polarity': 0,
            'flip_encoder_polarity': 0,
            'k_calibration_step': 0.3,
            'iMax_neg': -7.7,
            'iMax_pos': 7.7,
            'i_contact_neg': -2.0,
            'i_contact_pos': 2.0,
            'i_safety_feedforward': 0.0,
            'toff_setting': 0 ,
            'decay_setting': 0,
            'pKd_d': 0.05,
            'pKi_d': 5.0,
            'pKi_limit': 200.0,
            'pKp_d': 100.0,
            'pLPF': 100,
            'voltage_LPF': 1.0,
            'phase_advance_d': 1.8,
            'pos_near_setpoint_d': 6.0,
            'safety_hold': 0,
            'safety_stiffness': 1.0,
            'vKd_d': 0,
            'vKi_d': 3.5,
            'vKi_limit': 2000,
            'vKp_d': 0.6,
            'vLPF': 30,
            'vTe_d': 50,
            'vel_near_setpoint_d': 3.5,
            'vel_status_LPF': 10.0,
            'coeff_acc_pos': -1.69, 
            'coeff_intercept_pos': 1269.28,
            'coeff_acc_neg': 2.96, 
            'coeff_intercept_neg': -1454.33,
            },
        'guarded_contact':{
            # Guarded contact sensitivities. Lower coefficients make the robot stop more easily upon contact.
            'off': 0,
          'sensitivity_default':{
              'coeff_sensitivity_pos': 0.5,
              'coeff_sensitivity_neg': 0.5
          },
            'sensitivity_high':{
              'coeff_sensitivity_pos': 0.0,
              'coeff_sensitivity_neg': 0.0
          },
            'sensitivity_low':{
              'coeff_sensitivity_pos': 1.0,
              'coeff_sensitivity_neg': 1.0
          }
        },
        'holding_torque': 1.26,
        'motion': {
            'accel': 15,
            'vel': 25},
        'rated_current': 2.8,
        'transport':{
            'qid': 2,
            'default_backend': 1
        },
    },
    'hello-motor-omni-1': {
        'gains': {
            'drv8262_min_vref':25, #76: 10, 56: 25
            'effort_LPF': 2.0,
            'enable_guarded_mode': 0,
            'enable_runstop': 1,
            'enable_sync_mode': 1,
            'enable_vel_watchdog': 1,
            'flip_effort_polarity': 0,
            'flip_encoder_polarity': 0,
            'k_calibration_step': 0.3,
            'iMax_neg': -7.7,
            'iMax_pos': 7.7,
            'i_contact_neg': -2.0,
            'i_contact_pos': 2.0,
            'i_safety_feedforward': 0.0,
            'toff_setting': 0 ,
            'decay_setting': 0,
            'pKd_d': 0.05,
            'pKi_d': 5.0,
            'pKi_limit': 200.0,
            'pKp_d': 100.0,
            'pLPF': 100,
            'voltage_LPF': 1.0,
            'phase_advance_d': 1.8,
            'pos_near_setpoint_d': 6.0,
            'safety_hold': 0,
            'safety_stiffness': 1.0,
            'vKd_d': 0,
            'vKi_d': 3.5,
            'vKi_limit': 2000,
            'vKp_d': 0.6,
            'vLPF': 30,
            'vTe_d': 50,
            'vel_near_setpoint_d': 3.5,
            'vel_status_LPF': 10.0,
            'coeff_acc_pos':0.89, 
            'coeff_intercept_pos':741.12,
            'coeff_acc_neg':0.99, 
            'coeff_intercept_neg':-985.91,
            },
        'guarded_contact':{
            # Guarded contact sensitivities. Lower coefficients make the robot stop more easily upon contact.
            'off':0,
          'sensitivity_default':{
              'coeff_sensitivity_pos': 0.5,
              'coeff_sensitivity_neg': 0.5
          },
            'sensitivity_high':{
              'coeff_sensitivity_pos': 0.0,
              'coeff_sensitivity_neg': 0.0
          },
            'sensitivity_low':{
              'coeff_sensitivity_pos': 1.0,
              'coeff_sensitivity_neg': 1.0
          }
        },
        'holding_torque': 1.26,
        'motion': {
            'accel': 15,
            'vel': 25},
        'rated_current': 2.8,
        'transport':{
            'qid': 1,
            'default_backend': 1
        }},
    'hello-motor-omni-0': {
        'gains': {
            'drv8262_min_vref':25, #76: 10, 56: 25
            'effort_LPF': 2.0,
            'enable_guarded_mode': 0,
            'enable_runstop': 1,
            'enable_sync_mode': 1,
            'enable_vel_watchdog': 1,
            'flip_effort_polarity': 0,
            'flip_encoder_polarity': 0,
            'k_calibration_step': 0.3,
            'iMax_neg': -7.7,
            'iMax_pos': 7.7,
            'i_contact_neg': -2.0,
            'i_contact_pos': 2.0,
            'i_safety_feedforward': 0.0,
            'toff_setting': 0 ,
            'decay_setting': 0,
            'pKd_d': 0.05,
            'pKi_d': 5.0,
            'pKi_limit': 200.0,
            'pKp_d': 100.0,
            'pLPF': 100,
            'voltage_LPF': 1.0,
            'phase_advance_d': 1.8,
            'pos_near_setpoint_d': 6.0,
            'safety_hold': 0,
            'safety_stiffness': 1.0,
            'vKd_d': 0,
            'vKi_d': 3.5,
            'vKi_limit': 2000,
            'vKp_d': 0.6,
            'vLPF': 30,
            'vTe_d': 50,
            'vel_near_setpoint_d': 3.5,
            'vel_status_LPF': 10.0,
            'coeff_acc_pos': 0.73, 
            'coeff_intercept_pos': 1132.0,
            'coeff_acc_neg': -0.07, 
            'coeff_intercept_neg': -864.24,
            },
        'guarded_contact':{
            # Guarded contact sensitivities. Lower coefficients make the robot stop more easily upon contact.
            'off':0,
          'sensitivity_default':{
              'coeff_sensitivity_pos': 0.5,
              'coeff_sensitivity_neg': 0.5
          },
            'sensitivity_high':{
              'coeff_sensitivity_pos': 0.0,
              'coeff_sensitivity_neg': 0.0
          },
            'sensitivity_low':{
              'coeff_sensitivity_pos': 1.0,
              'coeff_sensitivity_neg': 1.0
          }
        },
        'holding_torque': 1.26,
        'motion': {
            'accel': 15,
            'vel': 25},
        'rated_current': 2.8,
        'transport':{
            'qid': 0,
            'default_backend': 1
        }},
    'hello-motor-arm':{
        'gains':{
            'drv8262_min_vref':25, #76: 10, 56: 25
            'effort_LPF': 10.0,
            'enable_guarded_mode': 1,
            'enable_runstop': 1,
            'enable_sync_mode': 1,
            'enable_vel_watchdog': 1,
            'flip_effort_polarity': 1,
            'flip_encoder_polarity': 1,
            'iMax_neg': -7.7,
            'iMax_pos': 7.7,
            'i_contact_neg': -2.0,
            'i_contact_pos': 2.0,
            'i_safety_feedforward': 0.0,
            'k_calibration_step':0.3,
            'toff_setting': 0 ,
            'decay_setting': 0,
            'pKd_d': 0.05,
            'pKi_d': 10,
            'pKi_limit': 200.0,
            'pKp_d': 125.0,
            'pLPF': 100,
            'voltage_LPF':1.0,
            'phase_advance_d': 1.8,
            'pos_near_setpoint_d': 6.0,
            'safety_hold': 0,
            'safety_stiffness': 0.0,
            'vKd_d': 0,
            'vKi_d': 0.005,
            'vKi_limit': 200,
            'vKp_d': 0.2,
            'vLPF': 30,
            'vTe_d': 50,
            'vel_near_setpoint_d': 3.5,
            'vel_status_LPF': 10.0,
            'coeff_acc_pos': -0.15, 
            'coeff_intercept_pos': 798.37,
            'coeff_acc_neg': -5.31, 
            'coeff_intercept_neg': -800.62,
            },
        'holding_torque': 1.26,
        'motion':{
            'accel': 15,
            'vel': 25},
        'rated_current': 2.8,
        'transport':{
            'qid': 3,
            'default_backend': 1
        },
        'guarded_contact':{
            # Guarded contact sensitivities. Lower coefficients make the robot stop more easily upon contact.
            'off': 0,
          'sensitivity_default':{
              'coeff_sensitivity_pos': 0.5,
              'coeff_sensitivity_neg': 0.5
          },
            'sensitivity_high':{
              'coeff_sensitivity_pos': 0.0,
              'coeff_sensitivity_neg': 0.0
          },
            'sensitivity_low':{
              'coeff_sensitivity_pos': 1.0,
              'coeff_sensitivity_neg': 1.0
          }
        }},
    'hello-motor-lift':{
            'gains':{
            'drv8262_min_vref':10, #76: 10, 56: 25
            'effort_LPF': 2.0,
            'enable_guarded_mode': 1,
            'enable_runstop': 1,
            'enable_sync_mode': 1,
            'enable_vel_watchdog': 1,
            'flip_effort_polarity': 0,
            'flip_encoder_polarity': 0,
            'k_calibration_step': 0.3,
            'iMax_neg': -6.7,
            'iMax_pos': 6.7,
            'i_contact_neg': -2.0,
            'i_contact_pos': 2.0,
            'i_safety_feedforward': 1.5,
            'toff_setting': 0 ,
            'decay_setting': 1,
            'pKd_d': 0.05,
            'pKi_d': 50.0,
            'pKi_limit': 200.0,
            'pKp_d': 125.0,
            'pLPF': 100,
            'voltage_LPF':1.0,
            'phase_advance_d': 1.8,
            'pos_near_setpoint_d': 6.0,
            'safety_hold': 1,
            'safety_stiffness': 0.0,
           'vKd_d': 0,
            'vKi_d': 3.5,
            'vKi_limit': 2000,
            'vKp_d': 0.3,
            'vLPF': 30,
            'vTe_d': 50,
            'vel_near_setpoint_d': 3.5,
            'vel_status_LPF': 10.0,
            'coeff_acc_pos': 50.99,
            'coeff_intercept_pos': 1024.65,
            'coeff_acc_neg': -4.37,
            'coeff_intercept_neg': 200.90,
            },
        'holding_torque': 1.9,
        'motion':{
            'accel': 15,
            'vel': 12},
        'rated_current': 2.95,
        'transport':{
            'qid': 4,
            'default_backend': 1
        },
        'guarded_contact':{
            # Guarded contact sensitivities. Lower coefficients make the robot stop more easily upon contact.
            'off': 0,
          'sensitivity_default':{
              'coeff_sensitivity_pos': 0.5,
              'coeff_sensitivity_neg': 0.5
          },
            'sensitivity_high':{
              'coeff_sensitivity_pos': 0.0,
              'coeff_sensitivity_neg': 0.0
          },
            'sensitivity_low':{
              'coeff_sensitivity_pos': 1.0,
              'coeff_sensitivity_neg': 1.0
          }
        }},
    'lift':{
        'usb_name': '/dev/hello-motor-lift',
        'use_vel_traj': 1,
        'calibration_range_bounds': [1.197,1.203 ],
        'i_feedforward': 1.7,
        # Absolute hardstop limits. Tune carefully to prevent physical damage.
        'range_m' : [0.0, 1.20], #Calder no shells, [0.0, 1.21], #Dali w/ shells, [0.0, 1.20]
        # Homing procedure settings. contact_sensitivity adjusts how hard the lift hits the hardstop.
        'homing': {'contact_sensitivity': 0.5,'end_pos':0.5,'v_m':0.15,'a_m':0.3,'to_positive_stop':True,'safety_hold':1,'safety_stiffness':0.2},
        #'homing': {'contact_sensitivity': 0.2,'end_pos':0.5,'v_m':0.15,'a_m':0.3,'to_positive_stop':True,'safety_hold':1,'safety_stiffness':0.7},
        'belt_pitch_m': 0.005,
          'motion':{
            # Predefined motion profiles (m/s, m/s^2)
            'default':{
              'accel_m': 0.3,
              'vel_m': 0.3},
            'fast':{
              'accel_m': 0.5,
              'vel_m': 0.4},
            'max':{
              'accel_m': 1.0,
              'vel_m': 0.5},
            'slow':{
              'accel_m': 0.2,
              'vel_m': 0.15},
        'vel_brakezone_factor': 0.01},
        'set_safe_velocity': 1,
          'pinion_t': 22},
    'imu':{
        'config': {
            'gyro_zero_offsets': [0.0, 0.0, 0.0],
            'gravity_vector_scale': 1.0,
            'mag_offsets': [0.0, 0.0, 0.0],
            'mag_softiron_matrix': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],#[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            'rate_gyro_vector_scale': 1.0,
            'accel_LPF': 100.0}},
    'power_periph':{
      'usb_name': '/dev/hello-power-periph',
      'transport':{
          'qid': 5,
          'default_backend': 1,
          },
      'base_fan_off': 70,
      'base_fan_on': 82,

      'config':{
        # Pitch/Roll derivative threshold to detect a base bump
        'bump_thresh': 20.0,
        'current_LPF': 10.0,
        'high_current_eoa_alert': 8.0,
        'runstop_at_high_current_eoa': 1,
        'disable_eoa_at_high_current_eoa': 1,
        'low_soc_alert': 10,
        'runstop_at_low_soc': 1,
        'high_current_alert': 9.5,
        'runstop_at_high_current': 0,
        'stop_at_runstop': 1,
        'temp_LPF': 1.0,
        'voltage_LPF': 1.0,
        'nuc_safe_shutdown':1},
      'firebase':{
        'url': 'NA',
        'api_key':'NA',
        'user_email':'NA',
        'user_password': 'NA',
        'network_ssid': 'NA',
        'network_password':'NA'}},
    'robot_server':{
        # 'control_loop_rate_Hz': 100,
        # 'network_loop_rate_Hz':50,
        },
    # ########### ROUTINES ################################
    'routine_manager':{'controllers': ['routine_nop', 'routine_blind_dock', 'routine_lift_home','routine_arm_home',
                         'routine_wrist_joint_home','routine_end_of_arm_home','routine_robot_home','routine_robot_stow',
                         'routine_wrist_handedness'],},
    'routine_nop':{
        'py_module_name': 'stretch4_body.behavior.routines.routine',
        'py_class_name': 'RoutineNOP',
        'enabled': 1
    },
    'routine_robot_stow':{
        'py_module_name': 'stretch4_body.behavior.routines.routine_stow',
        'py_class_name': 'RoutineRobotStow',
        'exclude_sentry_pause': ['sentry_status_logger','sentry_ubuntu_power_management','sentry_cpu_temp'],
        'exclude_safe_motion_pause': ['safe_motion_overtilt_avoid'],
        'enabled': 1
    },
    'routine_wrist_handedness':{
        'py_module_name': 'stretch4_body.behavior.routines.routine_wrist_handedness',
        'py_class_name': 'RoutineWristHandedness',
        'lift_min': 0.35, # No handedness change (routine, gamepad or EndOfArmClient) at or below this lift height (m), so the wrist clears the ground and base
        'pos_tolerance_rad': 0.05,
        't_motion_start': 0.5,
        'timeout': 15.0,
        'enabled': 1
    },
    'routine_lift_home': {
        'py_module_name': 'stretch4_body.behavior.routines.routine_homing',
        'py_class_name': 'RoutineLiftHome',
        'required_subsystems': ['lift'],
        'enabled': 1
    },
    'routine_blind_dock': {
        'py_module_name': 'stretch4_body.behavior.routines.routine_blind_dock',
        'py_class_name': 'RoutineBlindDock',
        'required_subsystems': ['omnibase','power_periph'],
        'num_retries': 3,
        't_settle': 1.0,
        'enabled': 1
    },
    'routine_arm_home': {
        'py_module_name': 'stretch4_body.behavior.routines.routine_homing',
        'py_class_name': 'RoutineArmHome',
        'required_subsystems': ['arm'],
        'enabled': 1
    },
    'routine_wrist_joint_home': {
        'py_module_name': 'stretch4_body.behavior.routines.routine_homing',
        'py_class_name': 'RoutineWristJointHome',
        'enabled': 1
    },
    'routine_end_of_arm_home': {
        'py_module_name': 'stretch4_body.behavior.routines.routine_homing',
        'py_class_name': 'RoutineEndOfArmHome',
        'enabled': 1
    },
    'routine_robot_home': {
        'py_module_name': 'stretch4_body.behavior.routines.routine_homing',
        'py_class_name': 'RoutineRobotHome',
        'exclude_sentry_pause': ['sentry_status_logger','sentry_ubuntu_power_management','sentry_cpu_temp','sentry_lidar_idle'],
        'exclude_safe_motion_pause': ['safe_motion_overtilt_avoid'],
        'enabled':1
    },

    ############## SENTRIES #############################
    'sentry_manager': {'controllers':[
        'sentry_status_logger',
        'sentry_self_collision', 
        'sentry_ubuntu_power_management', 
        'sentry_battery_mgmt',
        'sentry_joint_runaway',
        'sentry_limit_vel_on_pose',
        'sentry_omnibase_guarded_contact', 
        'sentry_cpu_temp',
        'sentry_lidar_idle',
        'sentry_eye_animations']},
    'sentry_eye_animations': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_eye_animations',
        'py_class_name': 'SentryEyeAnimations',
        'behavior': 'rainbow',
        'required_subsystems': ['power_periph'],
        'enabled': 1,
    },
    'sentry_limit_vel_on_pose': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_limit_vel_on_pose',
        'py_class_name': 'SentryLimitVelOnPose',
        # Height below which the lift is considered "low" for speed limit calculations
        'lift_lower_safe_height_m': 0.2,
        # Flags to reduce base speed depending on how extended the lift/arm are (to prevent tipping)
        'limit_omnibase_translation_by_lift': 1,
        'limit_omnibase_rotation_by_arm': 0,
        'limit_omnibase_rotation_by_lift': 1,
        'required_subsystems': ['omnibase', 'arm', 'lift'],
        'enabled':1,
    },
    'sentry_self_collision': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_self_collision',
        'py_class_name': 'SentrySelfCollision',
        'urdf_joints_to_sentry':['lift_joint','arm_l1_joint','arm_l2_joint','arm_l3_joint','arm_l4_joint','wrist_yaw_joint','wrist_pitch_joint','wrist_roll_joint'],
        'required_subsystems': ['arm', 'lift','end_of_arm'],
        'enabled': 1,
    },
    'sentry_omnibase_guarded_contact': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_omnibase_guarded_contact',
        'py_class_name': 'SentryOmniBaseGuardedContact',
        'required_subsystems': ['omnibase', 'power_periph'],
        'enabled': 1,
    },
    'sentry_joint_runaway': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_joint_runaway',
        'py_class_name': 'SentryJointRunaway',
        'required_subsystems': ['power_periph'],
        'enabled': 1,
        'lift_runaway_vel':1.25
    },
    'sentry_battery_mgmt': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_battery_mgmt',
        'py_class_name': 'SentryBatteryMgmt',
        'required_subsystems': ['power_periph'],
        'enabled': 1,
        'enable_audio_alert': 1,
        'alert_period_low_battery': 20.0,
        'alert_period_shutdown': 5.0,
        'soc_low_battery_warning':20.0,
        'soc_shutdown_warning':1.0, #Will shutdown at 0 SOC
        'low_voltage_shutdown_warning': 25.0 #Will shutdown at 24.85V
    },
    'sentry_ubuntu_power_management': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_ubuntu_power_management',
        'py_class_name': 'SentryUbuntuPowerManagement',
        'required_subsystems': [],
        'enabled': 1,
        'check_rate_seconds': 30,
        'power_profile': 'performance',
    },
    'sentry_status_logger': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_status_logger',
        'py_class_name': 'SentryStatusLogger',
        'required_subsystems': [],
        'enabled': 1,
        'check_rate': 100,
        'maximum_log_size_mb': 5000 # 5GB folder in ~/stretch_user/logs/status_logs
    },
    'data_collector': {   # stretch_data_collector, see docs/primer_data_collector.md
        'alerts': {
            'trend_s': 10,        # sample spacing for charger starts, load steps and capacity
            'clear_s': 60,
            'window_s': 300,      # voltage median and current mean
            'gap_s': 900,         # a longer gap between samples starts a new run
            'input_v': 30,        # 36 V rail below this: no input power
            'pack_ah': 19.4,
            'empty_soc': 5,
            # (gauge %, V) of a full pack discharging at curve_a, the mean of two packs run from full to empty
            'curve': [(0, 24.4), (3, 24.51), (8, 25.0), (13, 25.15), (18, 25.35), (23, 25.55), (28, 25.69), (33, 25.8),
                      (38, 25.88), (43, 25.92), (48, 25.97), (53, 26.0), (58, 26.03), (63, 26.08), (68, 26.14),
                      (73, 26.2), (78, 26.25), (88, 26.3), (100, 26.32)],
            'curve_a': -2.8,
            'curve_ohm': 0.067,
            'gauge_voltage': {'kind': 'power', 'level': 'fault', 'hold_s': 300, 'short_v': 0.22, 'min_soc': 30},
            'soc_jump': {'kind': 'power', 'level': 'warn', 'hold_s': 30, 'points': 30, 'charge_per_h': 36, 'only_s': 3600},
            'hard_stop': {'kind': 'power', 'level': 'warn', 'hold_s': 0, 'only_s': 3600},
            'no_input': {'kind': 'power', 'level': 'warn', 'hold_s': 30, 'moved_m': 0.1},
            'not_charging': {'kind': 'power', 'level': 'fault', 'hold_s': 180},
            'time_to_empty': {'kind': 'power', 'level': 'fault', 'hold_s': 60, 'minutes': 60},
            'pack_capacity': {'kind': 'power', 'level': 'warn', 'hold_s': 0, 'ah': 15.5, 'full_v': 28.4, 'empty_v': 24.95},
            'pack_resistance': {'kind': 'power', 'level': 'warn', 'hold_s': 0, 'ohm': 0.15, 'steps': 20, 'step_a': 2.0, 'step_s': 15},
            'charger_restarts': {'kind': 'power', 'level': 'warn', 'hold_s': 0, 'per_hour': 6},
            'bms_alarm': {'kind': 'power', 'level': 'warn', 'hold_s': 10,
                          'ignore': ['total_voltage_high', 'cell_voltage_high']},   # normal at the end of a charge
            'bms_link': {'kind': 'power', 'level': 'warn', 'hold_s': 60},
            'temperature': {'kind': 'power', 'level': 'fault', 'hold_s': 60, 'pack_c': 55, 'board_c': 70},
            'servo_temperature': {'kind': 'motion', 'level': 'warn', 'hold_s': 5, 'servo_c': 60},   # they cut out at 72
            'usb_device': {'kind': 'usb', 'level': 'fault', 'hold_s': 0},
            'server_silent': {'kind': 'loop', 'level': 'fault', 'hold_s': 0},
            'stall': {'kind': 'motion', 'level': 'warn', 'hold_s': 0},
            'throttled': {'kind': 'cpu', 'level': 'warn', 'hold_s': 0, 'ms': 3000},   # in window_s, short slowdowns are normal
            'loop_rate': {'kind': 'loop', 'level': 'warn', 'hold_s': 5, 'hz': 90},
            'cpu_current': {'kind': 'cpu', 'level': 'warn', 'hold_s': 600, 'amps': 2.5},
        },
        'power_state': {
            'hold_s': 10,         # a new state shows only after it lasted this long
            'on_a': 0.3,          # pack current that counts as charging or discharging
            'off_a': 0.1,         # and the one that ends it
            'input_v': 30,
            'full_soc': 95,       # charger off above this is normal, it restarts below
            'agree_a': 1.0,
            'stale_s': 5,
            'trend_s': 120,
            'trend_v': 0.3,       # voltage against the current's direction, after pack_ohm is taken out
            'trend_min_a': 1.0,
            'pack_ohm': 0.067,
        },
        'baselines': {
            'reading_s': 10,
            'min_values': 5,
            'readings_off': 3,    # readings in a row off the baseline before the alarm
            'spreads': 6,
            # learn: readings that make the baseline (360 is an hour of use, 7200 is 20 h).
            # min_change: smallest change that counts, negative when lower is worse
            'metrics': {
                'tracking error (rad)': {'kind': 'motion', 'learn': 360, 'min_change': 0.1},
                'current (A)': {'kind': 'motion', 'learn': 360, 'min_change': 0.5},
                'contacts per min': {'kind': 'motion', 'learn': 360, 'min_change': 6},
                'loop time (ms)': {'kind': 'loop', 'learn': 7200, 'min_change': 2},
                'loop jitter (Hz)': {'kind': 'loop', 'learn': 7200, 'min_change': 5},
                'serial errors per min': {'kind': 'serial', 'learn': 7200, 'min_change': 6},
                'CPU load (%)': {'kind': 'cpu', 'learn': 7200, 'min_change': 25},
                'CPU temperature (C)': {'kind': 'cpu', 'learn': 7200, 'min_change': 10},
                'lidar packets per s': {'kind': 'lidar', 'learn': 360, 'min_change': -100},
                'Wi-Fi level (dBm)': {'kind': 'link', 'learn': 7200, 'min_change': -12},
                'round trip (ms)': {'kind': 'link', 'learn': 7200, 'min_change': 40},
            },
        },
    },
    'sentry_cpu_temp': {
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_cpu_temp',
        'py_class_name': 'SentryCPUTemp',
        'required_subsystems': ['power_periph'],
        'enabled': 1,
        'loop_rate_Hz': 0.5,
        'base_fan_on': 60.0,
        'base_fan_off': 50.0,
        'fan_control': 1
    },
    'sentry_lidar_idle': {
        # Powers the head lidars down when nothing on the NUC consumes their data.
        # See docs/primer_behaviors.md, "Lidar idle sentry".
        'py_module_name': 'stretch4_body.behavior.sentries.sentry_lidar_idle',
        'py_class_name': 'SentryLidarIdle',
        'required_subsystems': ['power_periph'],
        'enabled': 1,                # 0: never cut the rail (rail behaves as before)
        'idle_timeout_s': 0,         # no consumer for this long, then rail off (0: at once)
        'min_on_s': 0,               # never cut sooner than this after an ON
        'poll_period_s': 1.0,        # /proc/net scan period, clamped to >= 1 s
        'udp_ports': [2368, 2378],   # lidar data ports (right, left)
        'lidar_ips': ['192.168.1.201', '192.168.1.202'],
        'ptc_port': 9347,
        'ptc_counts_as_consumer': 1, # TCP sessions to a lidar PTC port keep it on
        'hold_timeout_s': 0,         # client set_lidar_on hold length, 0: until released
        'pimu_state_max_age_s': 2.0, # ON only with a PIMU ACTIVE sample this fresh
        'restore_on_stop': 1,        # server stop powers the rail back if the sentry cut it
    },
    ############## SAFE MOTIONS #############################
    'safe_motion_manager': {'controllers': ['safe_motion_overtilt_avoid']},
    'safe_motion_line_sensor_vel_limit': {
        'py_module_name': 'stretch4_body.behavior.safe_motions.safe_motion_line_sensor_vel_limit',
        'py_class_name': 'SafeMotionLineSensorVelLimit',
        'required_subsystems': ['omnibase'],
        'enabled':0},
    'safe_motion_overtilt_avoid': {
        'py_module_name': 'stretch4_body.behavior.safe_motions.safe_motion_overtilt_avoid',
        'py_class_name': 'SafeMotionOvertiltAvoid',
        # Angles (deg) before the robot pauses motion to prevent tipping over
        'gravity_tilt_thresh_deg':{'default':6.0,'conservative':9.0,'aggressive':3.0},
        'enable_gravity_tilt':1,
        'required_subsystems': ['omnibase','power_periph'],
        'enabled':1,
        'enable_rerun_viz':0,
        'enable_audio_alert':1,
        'alert_period': 2.0
    },
    # ##################### Robot #################################
    'robot': {
        'batch_name': 'NA',
        'serial_no': 'NA',
        'model_name': 'SE4',
        'display_name': '',
        'subsystems': ['lift', 'arm', 'omnibase', 'end_of_arm', 'power_periph'],
        'tool': 'eoa_wrist_dw4_tool_sg4',
        'enable_rate_log':1,
        'max_rate_log_samples':10000,
        'guarded_contact':{
            # Profiles defining how sensitive the robot should be to unexpected forces (collisions) during different activities
            'off':0,
            'default':{
                    'lift':'sensitivity_default',
                    'arm':'sensitivity_default',
                    'omnibase':'sensitivity_default'
            },
            'high_sensitivity_nav':{
                    'lift':'sensitivity_default',
                    'arm':'sensitivity_default',
                    'omnibase':'sensitivity_high'
            },
            'high_sensitivity_manipulation':{
                    'lift':'sensitivity_high',
                    'arm':'sensitivity_high',
                    'omnibase':'sensitivity_high'
            },
            'strong_manipulation':{
                    'lift':'sensitivity_low',
                    'arm':'sensitivity_low',
                    'omnibase':'sensitivity_default'
            },
        },
        'direct':{
            'start_body_thread':True,
            'start_eoa_thread':True,
            'start_sys_mon_thread':True,
            'EOAStatusThread_Hz': 15.0,
            'BodyStatusThread_Hz': 25.0,
            'SystemMonitorThread_Hz': 15.0,
            'SystemMonitorThread_monitor_downrate_int': 2,
            'SystemMonitorThread_trace_downrate_int': 1,
            'SystemMonitorThread_sentry_downrate_int': 1,
            'use_monitor': 0,
            'use_trace': 0,
            'use_sentries': 1},
        'server': {
            'control_loop_rate_Hz': 100,
            'max_push_command_rate_Hz':     100,
            'subsystems': [],#'line_sensor_loop'],
            #Control thread and device transport threads: keep off the low-power E-cores, SCHED_FIFO
            #when the user has an rtprio limit (see stretch4_body/core/scheduling.py)
            'scheduling': {'cpus': 'p+e', 'rt_priority': 10},
        },
    },
    'robot_monitor':{
        'monitor_runstop': 1,},
    'robot_sentry':{
        'omnibase':{
            'fast_motion_allowed_on_stow':0},
        'power_periph':{'fan_control': 1}},
    'robot_trace':{
        'n_samples_per_file':100,
        'duration_limit_minutes':10.0
    },
    'self_collision_mujoco':{
        'SE4':{'k_brake_distance': {'lift': 1.1, 'arm': 1.1,'wrist_pitch':1.1,'wrist_yaw':1.1,'wrist_roll':1.1},
               # 'ignore_links': ['wheel_0_link','wheel_1_link', 'wheel_2_link', 'wrist_link','gripper_camera_link','tool_attachment_site_link','camera_right_link',
               #                  'camera_left_link','camera_center_link'],
               'ignore_links': ['wheel_0_link','wheel_1_link', 'wheel_2_link','tool_attachment_site_link', 'grasp_center_link'],
               'exclusions':[
                   ["head_link", "lift_link"],
                   ["base_link", "mast_link"],
                   ["lift_link", "mast_link"],
                   ["lift_link", "head_link"],
                   ["arm_l0_link","head_link"],

                   ["wrist_link", "arm_l4_link"],
                   ["wrist_link", "arm_l3_link"],
                   ["wrist_link", "arm_l2_link"],
                   ["wrist_link", "arm_l1_link"],
                   ["wrist_link", "arm_l0_link"],
                   ["wrist_link", "lift_link"],

                   ["arm_l0_link", "arm_l1_link"],
                   ["arm_l0_link", "arm_l2_link"],
                   ["arm_l0_link", "arm_l3_link"],
                   ["arm_l0_link", "arm_l4_link"],
                   ["arm_l0_link", "lift_link"],
                   ["arm_l0_link", "mast_link"],

                   ["arm_l1_link", "arm_l2_link"],
                   ["arm_l1_link", "arm_l3_link"],
                   ["arm_l1_link", "arm_l4_link"],
                   ["arm_l1_link", "lift_link"],


                   ["arm_l2_link", "arm_l3_link"],
                   ["arm_l2_link", "arm_l4_link"],
                   ["arm_l2_link", "lift_link"],

                   ["arm_l3_link", "arm_l4_link"],
                   ["arm_l3_link", "lift_link"],

                   ["arm_l4_link", "lift_link"],

                   ["wrist_yaw_link", "arm_l0_link"],
                   ["wrist_yaw_link", "arm_l1_link"],
                   ["wrist_yaw_link", "arm_l2_link"],
                   ["wrist_yaw_link", "arm_l3_link"],
                   ["wrist_yaw_link", "arm_l4_link"],


                    ]},
        'eoa_wrist_dw4_tool_sg4':{'k_brake_distance': {},
               'exclusions':[
                   ["gripper_finger_left_link", "wrist_pitch_link"],
                   ["gripper_finger_left_link", "gripper_finger_right_link"],
                   ["gripper_finger_left_link", "gripper_fingertip_right_link"],
                   ["gripper_finger_right_link", "wrist_pitch_link"],
                   ["gripper_finger_right_link","gripper_fingertip_left_link"],
                   ["gripper_fingertip_left_link","gripper_fingertip_right_link"],
                   ["aruco_fingertip_left_link","aruco_fingertip_right_link"],
                   ["aruco_fingertip_left_link","gripper_finger_right_link"],
                   ["aruco_fingertip_left_link","gripper_fingertip_right_link"],
                   ["aruco_fingertip_right_link","gripper_finger_left_link"],
                   ["aruco_fingertip_right_link","gripper_fingertip_left_link"],

               ]},
        'eoa_wrist_dw4_tool_sg4_v2':{'k_brake_distance': {},
               'exclusions':[
                   ["gripper_finger_left_link", "wrist_pitch_link"],
                   ["gripper_finger_left_link", "gripper_finger_right_link"],
                   ["gripper_finger_left_link", "gripper_fingertip_right_link"],
                   ["gripper_finger_right_link", "wrist_pitch_link"],
                   ["gripper_finger_right_link","gripper_fingertip_left_link"],
                   ["gripper_fingertip_left_link","gripper_fingertip_right_link"],
                   ["aruco_fingertip_left_link","aruco_fingertip_right_link"],
                   ["aruco_fingertip_left_link","gripper_finger_right_link"],
                   ["aruco_fingertip_left_link","gripper_fingertip_right_link"],
                   ["aruco_fingertip_right_link","gripper_finger_left_link"],
                   ["aruco_fingertip_right_link","gripper_fingertip_left_link"],

               ]},
        'eoa_wrist_dw4_tool_pg4':{'k_brake_distance': {},
               'ignore_links': ['aruco_fingertip_right_link','aruco_fingertip_left_link'],
               'exclusions':[
                   ["finger_left_link", "finger_right_link"],
               ]},
        'eoa_wrist_dw4_tool_nil':{'k_brake_distance': {},
               'exclusions':[

               ]},
        'eoa_wrist_dw4_tool_tablet':{'k_brake_distance': {},
               'exclusions':[

               ]},
        'eoa_wrist_dw4_tool_calibration':{'k_brake_distance': {},
               'exclusions':[

               ]}},
    'self_collision_loop': {
        'loop_rate_Hz': 60.0},
    'stretch_gamepad':{
        'enable_fn_button': 0,
        'function_cmd':'',
        'press_time_span':5},
    'params':['stretch_body.robot_params_SE4_eoa'],
    'ros': {
        'joints': [{
            'py_module_name': 'stretch_core.command_groups',
            'py_class_name': 'LiftCommandGroup',
        },
        {
            'py_module_name': 'stretch_core.command_groups',
            'py_class_name': 'ArmCommandGroup',
        },
        {
            'py_module_name': 'stretch_core.command_groups',
            'py_class_name': 'MobileBaseCommandGroup',
        },
        {
            'py_module_name': 'stretch_core.command_groups',
            'py_class_name': 'WristYawCommandGroup',
        },
        {
            'py_module_name': 'stretch_core.command_groups',
            'py_class_name': 'WristPitchCommandGroup',
        },
        {
            'py_module_name': 'stretch_core.command_groups',
            'py_class_name': 'WristRollCommandGroup',
        }],
    }
    }


# #################################################################################
# Dynamic User Tools Loading
# Automatically check ~/stretch_user/user_tools for user-added tools
# #################################################################################
try:
    import os
    import copy
    import yaml

    from stretch4_body.core.user_tool_paths import user_tool_dirs

    def _merge_dicts(d1, d2):
        """Recursively deep-merges d2 into d1."""
        for k, v in d2.items():
            if isinstance(v, dict) and k in d1 and isinstance(d1[k], dict):
                _merge_dicts(d1[k], v)
            else:
                d1[k] = copy.deepcopy(v)

    _user_tools_dirs = user_tool_dirs()
    for _user_tools_dir in _user_tools_dirs:
        if os.path.exists(_user_tools_dir):
            _subdirs = [d for d in os.listdir(_user_tools_dir) if os.path.isdir(os.path.join(_user_tools_dir, d))]
            for _tool_name in _subdirs:
                if _tool_name not in nominal_params['supported_eoa']:
                    nominal_params['supported_eoa'].append(_tool_name)

                    # Format a user-friendly name, e.g., "user_eoa_mytool" -> "User Eoa Mytool"
                    _display_name = _tool_name.replace('_', ' ').title()
                    nominal_params['supported_eoa_metadata'][_tool_name] = {
                        'name': _display_name,
                        'description': f'User-defined custom end-of-arm tool located in {_user_tools_dir}/{_tool_name}.'
                    }

                    # Default configuration inherits from NIL/passive tool
                    _default_tool_params = copy.deepcopy(SE4_eoa_wrist_dw4_tool_nil)
                    _default_tool_params['py_class_name'] = 'EOA_Wrist_DW4_Tool_NIL'
                    _default_tool_params['py_module_name'] = 'stretch4_body.subsystem.end_of_arm.end_of_arm_tools'

                    _tool_dir_path = os.path.join(_user_tools_dir, _tool_name)

                    _tool_custom_params = {}
                    _params_file = os.path.join(_tool_dir_path, "tool_params.yaml")
                    if os.path.exists(_params_file):
                        try:
                            with open(_params_file, 'r') as _f:
                                _tool_custom_params = yaml.safe_load(_f) or {}
                            _merge_dicts(_default_tool_params, _tool_custom_params)
                        except Exception as _pe:
                            print(f"Warning: Failed to load tool_params.yaml for {_tool_name}: {_pe}")

                    # Synthesize the tool's own entry in 'devices' from the shared servo
                    # baseline, so tool_params.yaml states only what differs. Its key is the
                    # tool name, which is what ToolMetadata.tool_name returns.
                    _servo = copy.deepcopy(SE4_eoa_tool_servo_DW4)
                    _merge_dicts(_servo, {_k: _v for _k, _v in _tool_custom_params.items()
                                          if _k not in SE4_eoa_tool_level_keys})
                    _driver_module = _tool_custom_params.get('driver_module_name')
                    _driver_class = _tool_custom_params.get('driver_class_name')
                    if _driver_module and _driver_class:
                        _servo['py_module_name'] = _driver_module
                        _servo['py_class_name'] = _driver_class
                        _missing = [_k for _k in SE4_eoa_tool_servo_required_DW4 if _k not in _servo]
                        if _missing:
                            print(f"Warning: tool_params.yaml for {_tool_name} is missing required "
                                  f"servo parameters {_missing}; its servo will not be loaded.")
                        else:
                            _default_tool_params.setdefault('devices', {})[_tool_name] = _servo

                    nominal_params[_tool_name] = _default_tool_params

                    # Also populate under self_collision_mujoco
                    if 'self_collision_mujoco' in nominal_params:
                        nominal_params['self_collision_mujoco'][_tool_name] = _default_tool_params.get(
                            'self_collision_mujoco', {
                                'k_brake_distance': {},
                                'exclusions': []
                            }
                        )
except Exception as _e:
    print(f"Warning: Failed to dynamically load user tools in robot_params_SE4: {_e}")


