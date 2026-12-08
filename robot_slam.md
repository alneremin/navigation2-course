# Robot SLAM

<img src="content/slam_toolbox_demo.gif" width="1000" alt="drawing" />

## Оглавление
- [Настройка SLAM](#настройка-slam)
    - [Настройка launch и yaml конфигурации](#настройка-launch-и-yaml-конфигурации)
    - [Тюнинг параметров slam_toolbox](#тюнинг-параметров-slam_toolbox)
- [Запуск!](#запуск)
    - [Запуск модуля SLAM](#запуск-модуля-slam)
    - [Построение и сохранение карты](#построение-и-сохранение-карты)

## Настройка SLAM

### Настройка launch и yaml конфигурации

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

### Тюнинг параметров slam_toolbox

В YAML файл мы скопировали настройки SLAM по умолчанию. Эти настройки можно изменять под свои задачи. Разберем каждый набор параметров. Поскольку графовый SLAM является оптимизационной задачей, в методе применяется решатель (отдельный алгоритм, который будет находить оптимальные позы через метод наименьших квадратов). По умолчанию используется библиотека Ceres.

```yaml
    ...
slam_toolbox:
  ros__parameters:
    ...
    solver_plugin: solver_plugins::CeresSolver # указываем, что будем использовать библиотеку Ceres для решения задачи наименьших квадратов
    
    # указываем настройки библиотеки
    ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
    ceres_preconditioner: SCHUR_JACOBI
    ceres_trust_strategy: LEVENBERG_MARQUARDT
    ceres_dogleg_type: TRADITIONAL_DOGLEG
    ceres_loss_function: None
    ...
```

Для работы SLAM нужно также настроить параметры ROS. В нашем случае это названия СК карты, одометрии робота и его базы - это подсказка для SLAM, какое сообщение публиковать в /tf. Отдельно настраивается название топика, в который публикует дальномер. Флаг use_map_saver позволяет сохранять карту через сервис внутри самого узла SLAM. И последнее - это режим работы, slam_toolbox мы можем использовать как SLAM, а можем использовать только как метод локализации (но он не работает аналогично методу AMCL, оптимизация все равно будет выполняться).

```yaml
    ...
slam_toolbox:
  ros__parameters:
    ...
    odom_frame: odom
    map_frame: map
    base_frame: base_footprint
    scan_topic: /scan
    use_map_saver: true
    mode: mapping #localization
    ...
```

Следующий набор параметров - это ограничения и таймауты, накладываемые на данные.

```yaml
    ...
slam_toolbox:
  ros__parameters:
    ...
    debug_logging: false # при значении True включает подробное отладочное логирование
    throttle_scans: 1 # количество сканов, которое нужно пропустить перед обработкой следующего. 1 означает обработку каждого скана
    transform_publish_period: 0.02 # период публикации трансформации map -> odom в секундах. 0.02 соответствует частоте 50 Гц
    map_update_interval: 5.0 # интервал обновления и публикации карты (OccupancyGrid) в секундах
    resolution: 0.01 # разрешение карты в метрах на ячейку
    restamp_tf: false # при значении false время трансформации не изменяется на текущее время, а используется время сообщения скана
    min_laser_range: 0.0 # минимальное расстояние, используемое для построения карты
    max_laser_range: 20.0 # максимальное расстояние, используемое для построения карты
    minimum_time_interval: 0.5 # минимальный интервал времени между обрабатываемыми сканами в синхронном режиме в секундах 
                               # 0.5 сек = 2 Гц, то есть обрабатываем только 2 показания с дальномера в секунду
    transform_timeout: 0.2 # таймаут ожидания трансформаций
    tf_buffer_duration: 30. # длительность хранения сообщений TF в буфере в секундах
    stack_size_to_use: 40000000 # размер стека, используемый для сериализации/десериализации больших карт
    enable_interactive_mode: true # при значении True включает интерактивный режим для визуализации в RViz
    ...
```

Последний класс параметров - это настройка самого метода SLAM.

```yaml
    ...
slam_toolbox:
  ros__parameters:
    ...
    use_scan_matching: true # при значении True включает сопоставление сканов для уточнения позы на основе одометрии
                            # итоговая поза = колесная одометрия + уточнение через сопоставление
    use_scan_barycenter: true # при значении True использует барицентр (вычисленный центр масс облака точек этого скана) 
                              # скана вместо позы скана для сопоставления
    minimum_travel_distance: 0.5 # минимальное пройденное расстояние (в метрах) перед добавлением нового узла в граф поз
    minimum_travel_heading: 0.5 # минимальный угол поворота (в радианах) перед добавлением нового узла в граф поз
    check_min_dist_and_heading_precisely: false # при значении False проверка минимального расстояния и угла выполняется приблизительно, без точного сравнения
    scan_buffer_size: 10 # количество сканов, хранящихся в буфере для сопоставления
    scan_buffer_maximum_scan_distance: 10.0 # максимальное расстояние от текущей позы, после которого скан удаляется из буфера
    link_match_minimum_response_fine: 0.1 # минимальный порог качества точного сопоставления, чтобы связь между сканами считалась действительной
    link_scan_maximum_distance: 1.5 # максимальное расстояние между связываемыми сканами
    loop_search_maximum_distance: 3.0 # максимальное расстояние поиска для замыкания цикла
    do_loop_closing: true # при значении True включает обнаружение замыкания цикла для коррекции накопленной ошибки
    loop_match_minimum_chain_size: 10 # минимальный размер цепочки узлов для образования замыкания цикла
    loop_match_maximum_variance_coarse: 3.0 # максимальная дисперсия для грубого поиска замыкания цикла
    loop_match_minimum_response_coarse: 0.35 # минимальный порог качества грубого сопоставления при замыкании цикла
    loop_match_minimum_response_fine: 0.45 # минимальный порог качества точного сопоставления при замыкании цикла

    # параметры корреляции
    correlation_search_space_dimension: 0.5 # размер области поиска (в метрах) для корреляционного сопоставления сканов
    correlation_search_space_resolution: 0.01 # шаг сетки поиска для корреляционного сопоставления
    correlation_search_space_smear_deviation: 0.1 # величина сглаживания (размытия) для мультимодальных откликов при корреляции

    # параметры замыкания цепи
    loop_search_space_dimension: 8.0 # размер области поиска для замыкания цикла
    loop_search_space_resolution: 0.05 # шаг сетки поиска для замыкания цикла
    loop_search_space_smear_deviation: 0.03 # величина сглаживания для поиска замыкания цикла

    # параметры сопоставления сканов
    distance_variance_penalty: 0.5 # штраф за отклонение сопоставленного скана от позы одометрии по расстоянию
    angle_variance_penalty: 1.0 # штраф за отклонение сопоставленного скана от позы одометрии по углу

    fine_search_angle_offset: 0.00349 # диапазон углов (в радианах) для точного сопоставления
    coarse_search_angle_offset: 0.349 # диапазон углов (в радианах) для грубого сопоставления
    coarse_angle_resolution: 0.0349 # разрешение по углу для грубого поиска
    minimum_angle_penalty: 0.9 # минимальный штраф за угол, чтобы избежать взрывного роста ошибки
    minimum_distance_penalty: 0.5 # минимальный штраф за расстояние, чтобы избежать взрывного роста ошибки
    use_response_expansion: true # при значении True включает расширение отклика для улучшения сходимости сопоставления
    min_pass_through: 2 # количество лучей, которые должны пройти через ячейку, чтобы она считалась занятой или свободной
    occupancy_threshold: 0.1 # порог вероятности для классификации ячейки как занятой
    ...
```

> SLAM настроен! Теперь необходимо собрать, запустить все файлы запуска и построить карту с помощью SLAM!

## Запуск!

Предварительно выполним запуск мира Gazebo с роботом:

```bash
ros2 launch bmx_gazebo bmx_gazebo.launch.py x:=1.0 y:=1.0 world_path:=$(ros2 pkg prefix bmx_gazebo)/share/bmx_gazebo/worlds/empty.world
ros2 launch bmx_control control.launch.py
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

В еще одном окне запустим модуль телеоперации (или навигацию):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/bmx/bicycle_steering_controller/reference -p stamped:=True
# ИЛИ
ros2 launch bmx_navigation navigation.launch.py
```

Сохраним построенную карту:

```bash
mkdir -p maps/bmx_map
ros2 service call /bmx/map_saver/save_map nav2_msgs/srv/SaveMap "{map_topic: /bmx/map, map_url: $HOME/nav_ws/src/bmx_navigation/maps/bmx_map/bmx_map, image_format: pgm}"
```