"""Estación web: la página con la vista operador y la vista niño (robot 3D en vivo, dibujo, sesiones).

  ros2 launch muralistas_bringup estacion.launch.py            # y abrir http://localhost:8080
  ros2 launch muralistas_bringup estacion.launch.py puerto:=8090

Corre en la laptop. Desde la página se arrancan las sesiones (simulación o parte:=laptop del robot
real), siempre sin las pantallas de Tk. Desde una tablet en la misma red: http://<ip de la laptop>:8080
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from muralistas_comun import MURAL  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('puerto', default_value='8080', description='Puerto de la página'),
        Node(package='muralistas_web', executable='estacion', name='estacion', output='screen',
             parameters=[MURAL, {'port': LaunchConfiguration('puerto')}]),
    ])
