from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import FindExecutable
import os

def generate_launch_description():
    # Load environment variables from env_setup.sh
    env_setup_path = '/home/przemek/ros2_ws/src/barka-telemetry-handler/env_setup.sh'
    
    # Read and parse env_setup.sh
    env_vars = os.environ.copy()
    with open(env_setup_path, 'r') as f:
        for line in f:
            line = line.strip()
            if line.startswith('export '):
                line = line[7:]  # Remove 'export '
                if '=' in line:
                    key, value = line.split('=', 1)
                    # Remove quotes
                    value = value.strip('"').strip("'")
                    env_vars[key] = value
    
    # Get the path to webrtc_client startup script
    webrtc_script = '/home/przemek/ros2_ws/src/barka-telemetry-handler/webrtc_client/start_ros_server.sh'
    
    return LaunchDescription([
        # Start barka_system_simulator node in full simulation mode
        Node(
            package='barka_system_simulator',
            executable='barka_system_simulator_node',
            name='barka_system_simulator',
            output='screen',
            parameters=[{'real_data_mode': False}],
            additional_env=env_vars
        ),
        
        # Start telemetry_handler node
        Node(
            package='telemetry_handler',
            executable='telemetry_handler_node',
            name='telemetry_handler',
            output='screen',
            additional_env=env_vars
        ),
        
        # Start ros-server.js (WebRTC client)
        ExecuteProcess(
            cmd=[webrtc_script],
            output='screen',
            name='webrtc_ros_server',
            shell=True,
            additional_env=env_vars
        )
    ])
