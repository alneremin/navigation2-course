# Robot SLAM


## Оглавление
- [Настройка SLAM](#настройка-slam)
- [Запуск!](#запуск)
    - [Запуск модуля SLAM](#запуск-модуля-slam)
    - [Построение и сохранение карты](#построение-и-сохранение-карты)

## Настройка SLAM

Для работы метода одновременной локализации и картографирования (SLAM) необходимо настроить и запустить соответствующий узел. Отдельно нужно запустить узел, который будет сохранять в памяти созданную карту.

Создадим в проекте *bmx_navigation* в папке *launch* файл **slam.launch.py**, который и будет отвечать за запуск системы SLAM. Пока сделаем его пустым.

```python
from launch import LaunchDescription

def generate_launch_description():

    ld = LaunchDescription()

    return ld
```

Для работы SLAM нам нужно передать в файл пространство имен (чтобы запускать несколько роботов параллельно) и путь до YAML-файла с настройками. Укажем путь до файла с настройками по умолчанию: *config/slam_toolbox.yaml*. Поскольку будем работать с пространствами имен, сразу добавим подстановку namespace на место *<robot_namespace>* с помощью ReplaceString и подстановку namespace к родительским YAML-тегам через RewrittenYaml/ParameterFile.  


```python
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
from nav2_common.launch import ReplaceString

import os

def generate_launch_description():

    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')

    params_file = ReplaceString(
        source_file=params_file,
        replacements={'<robot_namespace>': ('/', namespace)}
    )

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    declare_namespace_cmd = DeclareLaunchArgument(
        name='namespace',
        default_value='bmx',
        description='Top-level namespace'
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        name='params_file',
        default_value=os.path.join(get_package_share_directory("bmx_navigation"), "config", "slam_toolbox.yaml"),
        description='SLAM parameters in yaml file to load'
    )

    ld = LaunchDescription()

    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_params_file_cmd)

    return ld
```

Добавим узел *map_saver_server* для сохранения карты; укажем, что параметры будем брать из файла *slam_toolbox.yaml*.

```python
...
from launch_ros.actions import Node

def generate_launch_description():

    ...

    map_saver_server_cmd = Node(
        package='nav2_map_server',
        executable='map_saver_server',
        output='screen',
        name='map_saver',
        respawn_delay=2.0,
        parameters=[configured_params],
        namespace=namespace
    )

    ld = LaunchDescription()

    ...

    ld.add_action(map_saver_server_cmd)

    return ld
```

Создадим файл *config/slam_toolbox.yaml*, укажем настройки для *map_saver*.

```yaml
map_saver:
  ros__parameters:
    save_map_timeout: 5.0 # время для получения карты из топика /bmx/map
    free_thresh_default: 0.25 # порог для свободных ячеек, если значение ячейки <= 0.25 * 100 = 25, тогда ячейка считается свободной
    occupied_thresh_default: 0.65 # порог для занятых ячеек, если значение ячейки >= 0.65 * 100 = 65, тогда ячейка считается занятой
    use_sim_time: true # используем время из топика /clock
```

Для работы загрузчика необходимо также добавить узел жизненного цикла.

```python
...

def generate_launch_description():

    ...

    lifecycle_manager_slam_cmd = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[configured_params],
        namespace=namespace
    )

    ld = LaunchDescription()

    ...

    ld.add_action(lifecycle_manager_slam_cmd)

    return ld
```

Настройки для узла жизненного цикла сразу зададим в *config/slam_toolbox.yaml*. Добавим название узла сохранения карты.

```yaml
lifecycle_manager_slam:
    ros__parameters:
        use_sim_time: True
        autostart: true
        node_names: ['map_saver']
        bond_timeout: 4.0
        attempt_respawn_reconnection: true
        bond_respawn_max_duration: 10.0
```

Теперь добавим в launch-файл сам узел SLAM, будем использовать пакет slam_toolbox, предлагающий графовый online SLAM по данным дальномера. Сразу укажем ремаппинги для топиков TF, для топика скана дальномера и для топиков карты.

```python
...

def generate_launch_description():

    ...

    slam_toolbox_cmd = Node(
        parameters=[configured_params],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('/scan', 'scan'), 
            ('/map', 'map'), 
            ('/map_metadata', 'map_metadata')
        ],
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        namespace=namespace
    )

    ld = LaunchDescription()

    ...
    ld.add_action(slam_toolbox_cmd)
    ld.add_action(lifecycle_manager_slam_cmd)

    return ld
```

Чтобы получить настройки slam_toolbox по умолчанию, обратимся к проекту slam_toolbox и найдем там файл *config/mapper_params_online_sync.yaml*:

```bash
code /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_sync.yaml
```
Скопируем содержимое файла в наш файл конфигурации, чтобы получилась следующая структура:
```yaml
map_saver:
    ...

lifecycle_manager_slam:
    ...

slam_toolbox:
  ros__parameters:
    ...
```

Добавим в конфигурационный файл еще два параметра - use_sim_time и use_lifecycle_manager (флаг для использования жизненного цикла для работы с slam_toolbox). Кроме того, добавим в список узлов жизненного цикла наш slam_toolbox.

```yaml
map_saver:
    ...

lifecycle_manager_slam:
    ros__parameters:
      use_sim_time: True
      autostart: true
      node_names: ['map_saver', 'slam_toolbox']
      bond_timeout: 4.0
      attempt_respawn_reconnection: true
      bond_respawn_max_duration: 10.0
    ...

slam_toolbox:
  ros__parameters:

    # General
    'use_lifecycle_manager': True
    'use_sim_time': True
    ...
```

SLAM настроен! Теперь необходимо собрать, запустить все файлы запуска и построить карту с помощью SLAM!

## Запуск!

Предварительно выполним запуск мира Gazebo с роботом:

```bash
ros2 launch bmx_gazebo bmx_gazebo.launch.py x:=1.0 y:=1.0 world_path:=$(ros2 pkg prefix bmx_gazebo)/share/bmx_gazebo/worlds/empty.world
```

### Запуск модуля SLAM

В другом терминале запускаем launch-файл SLAM:
```bash
source ~/nav_ws/install/setup.bash
ros2 launch bmx_navigation slam.launch.py
```

В случае каких-либо ошибок в пакетах выполняем дополнительно команды

```bash
sudo apt update
sudo apt upgrade
```

### Построение и сохранение карты

В новом терминале откроем RViz:

```bash
ros2 run rviz2 rviz2 --ros-args -r /tf:=/bmx/tf -r /tf_static:=/bmx/tf_static
```

В еще одном окне запустим модуль телеоперации:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/bmx/bicycle_steering_controller/reference -p stamped:=True
```

Сохраним построенную карту:

```bash
mkdir -p maps/bmx_map
ros2 service call /bmx/map_saver/save_map nav2_msgs/srv/SaveMap "{map_topic: /bmx/map, map_url: $HOME/nav_ws/src/bmx_navigation/maps/bmx_map/bmx_map, image_format: pgm}"
```