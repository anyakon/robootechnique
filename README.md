# Лабораторная: Puma 560 на платформе Wild Thumper (ArduPilot SITL + ROS 2)

Один робот в Gazebo Harmonic. **Колёса** получают команды от ArduPilot SITL (консоль MAVProxy,
`ArduPilotPlugin`, `wildthumper.parm`), **шесть суставов руки** — от `ros2_control`
(`joint_trajectory_controller`). Контуры не пересекаются: плагин ArduPilot знает только имена
колёсных суставов, контроллер руки — только `arm_*_joint`.

Стенд: Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic.

## Что в репозитории

| Путь | Назначение |
|---|---|
| `src/thumper_arm/` | **новый пакет** этой работы (описание робота, контроллеры, launch, RViz, мир, узлы) |
| `src/basic_robot/` | пакет курса: меши Wild Thumper и Puma 560; **не изменён** |
| `thumper-arm-start.sh` | запуск всего стенда: launch в фоне, затем SITL в этом терминале |
| `arm-demo.sh` | движение руки по именованным позам |
| `env.sh` | окружение (ROS, оверлей `ros_gz`/`gz_ros2_control`, плагин ArduPilot) |
| `sitl-start.sh`, `wildthumper.parm` | базовые, **не изменены** |

Состав `src/thumper_arm/`:

```
urdf/thumper_arm.urdf.xacro   сборка: платформа + рука + плагины (единственный источник описания)
urdf/rover.xacro              платформа: рамы, 6 качающихся подвесок с колёсами, балласт
urdf/puma560.xacro            рука Puma 560, fixed-сустав arm_mount на верхней плите
urdf/ardupilot.xacro          ArduPilotPlugin (только колёса), одометрия
urdf/control.xacro            ros2_control: 6 управляемых суставов руки + состояния колёс/подвески
urdf/inertia.xacro            макросы тензоров инерции
config/arm_controllers.yaml   joint_state_broadcaster, arm_controller
config/gz_bridge.yaml         мост Gazebo <-> ROS 2 (/clock, /tf одометрии, /odom, /imu)
config/arm_poses.yaml         именованные позы и последовательности для arm_demo
launch/thumper_arm.launch.py  запуск
rviz/thumper_arm.rviz         настроенный RViz2
worlds/proving_ground.sdf     мир (пол-плита, разметка, пилоны)
scripts/arm_demo.py           узел: action-клиент FollowJointTrajectory
scripts/verify_model.py       проверка модели без симулятора
tools/mesh_inertia.py         расчёт инерции звеньев руки по STL-мешам
```

## Установка

```bash
git submodule update --init --recursive
cd 3rdparty/ardupilot
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
./waf configure --board sitl
./waf rover
cd ../..

sudo apt update
sudo apt install ros-humble-desktop ros-dev-tools \
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ros2controlcli \
  ros-humble-joint-trajectory-controller ros-humble-controller-manager \
  ros-humble-rqt-joint-trajectory-controller ros-humble-joint-state-publisher-gui \
  ros-humble-vision-msgs ros-humble-gps-msgs ros-humble-actuator-msgs \
  gz-harmonic libgz-sim8-dev rapidjson-dev libopencv-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev

# ros_gz и gz_ros2_control из apt собраны под Fortress, нужна сборка под Harmonic
export GZ_VERSION=harmonic
mkdir -p ~/gz_ws/src
git clone --depth 1 --branch humble https://github.com/gazebosim/ros_gz.git ~/gz_ws/src/ros_gz
git clone --depth 1 --branch humble https://github.com/ros-controls/gz_ros2_control.git ~/gz_ws/src/gz_ros2_control
cd ~/gz_ws && source /opt/ros/humble/setup.bash
colcon build --packages-skip ign_ros2_control ign_ros2_control_demos ign_ros2_control_tests \
  --cmake-args -DGZ_VERSION=harmonic
cd -

# плагин ArduPilot для Gazebo
(cd 3rdparty/ardupilot_gazebo && mkdir -p build && cd build \
  && cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_POLICY_VERSION_MINIMUM=3.5 && make -j4)
```

`env.sh` сам ищет оверлей в `$GZ_WS`, `/opt/gz_ws`, `~/gz_ws`; путь к `libArduPilotPlugin.so`
launch-файл находит сам (`3rdparty/ardupilot_gazebo/build` или `$ARDUPILOT_GZ_PLUGIN_DIR`).

## Сборка

```bash
source env.sh            # ROS + gz_ws
./build-packages.sh      # colcon build --symlink-install  (-q: только basic_robot и thumper_arm)
```

В описании нет абсолютных путей: меши берутся через `package://`, пути к конфигам — через
`$(find thumper_arm)` в xacro и `FindPackageShare` в launch. Для `colcon test` проходят flake8,
pep257, xmllint и lint_cmake.

## Запуск

```bash
./thumper-arm-start.sh
```

Скрипт запускает `ros2 launch thumper_arm thumper_arm.launch.py`, ждёт, пока `arm_controller`
станет `active`, и затем в этом же терминале запускает `./sitl-start.sh` (SITL + MAVProxy).
Порядок запуска в launch-файле событийный, без таймеров:

```
robot_state_publisher + Gazebo + ros_gz_bridge
  -> создание робота из /robot_description
  -> joint_state_broadcaster
  -> arm_controller и RViz2
```

Все узлы работают на `use_sim_time`. Параметры launch: `headless:=true` (без GUI и RViz),
`rviz:=false`, `arm_gui:=true` (слайдеры `rqt_joint_trajectory_controller`), `spectator:=true`
(камера для записи), `lock_step:=0|1`, `x y z yaw`.

### Контур 1 — база через MAVProxy

После строки `ArduPilot Ready`:

```
mode MANUAL
arm throttle
rc 3 1600
rc 1 1420
rc 1 1500
rc 3 1500
```

`rc 3` — газ, `rc 1` — поворот. Первые ~10 с `arm throttle` отказывает
(`Accels inconsistent`, `Gyros inconsistent`) — повторите команду. Параметры
`wildthumper.parm` менять не нужно.

### Контур 2 — рука через ROS 2

Во втором терминале:

```bash
./arm-demo.sh                       # последовательность demo
./arm-demo.sh --sequence wave
./arm-demo.sh --poses reach raise home --speed 0.4
./arm-demo.sh --list
```

Либо напрямую, топиком или экшеном:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
 "{joint_names: [arm_waist_joint, arm_shoulder_joint, arm_elbow_joint, arm_wrist1_joint, arm_wrist2_joint, arm_wrist3_joint], points: [{positions: [0.8, 0.6, 0.6, 0.0, 0.3, 0.0], time_from_start: {sec: 4}}]}"
ros2 control list_controllers
```

### RViz2

Неподвижная система — `odom`; камера следует за `base_footprint`. `RobotModel` читает
`/robot_description`, звенья руки, подвеска и колёса двигаются по `/joint_states`
(их публикует `joint_state_broadcaster`), дерево TF
`odom -> base_footprint -> base_link -> ... -> arm_tool_link` замкнуто; переход `odom ->
base_footprint` — истинная одометрия Gazebo, пробрасываемая мостом в `/tf`.

## Модель и физика

* **Единое описание.** Один xacro даёт и URDF для RViz/`ros2_control`, и модель Gazebo
  (конвертация SDFormat). Корень `base_footprint` без массы стоит на земле, `base_link` — начало
  оригинальной модели.
* **Крепление руки.** `arm_mount` — `type="fixed"` между `top_plate_link` и `arm_base_link`
  (`preserveFixedJoint`, поэтому в Gazebo это тоже отдельный fixed-сустав). Фланец стоит на 1 мм
  выше коллизии плиты, пересечений нет.
* **Инерция.** Все звенья имеют `<inertial>`. У платформы тензоры считаются макросами по
  примитивам, у звеньев руки центр масс и полный тензор получены из STL-мешей
  (`tools/mesh_inertia.py`, постоянная плотность). Масса: платформа ~3 кг, рука 8.1 кг,
  балласт 22 кг (аккумулятор между рамами, ниже оси колёс, смещён назад, чтобы в позе `home`
  центр масс был над средней осью).
* **Подвеска.** Пружины и демпфирование шести качающихся рычагов усилены под нагрузку
  (стандартные 3 Н·м/рад рассчитаны на пустую платформу). Жёсткость подобрана по симуляции;
  в покое крен/тангаж ~0.1–0.3°, колебаний нет.
* **ArduPilotPlugin** оставлен как в базовом репозитории (`lock_step=1`, те же каналы 0 и 2,
  те же ПИД), изменены только имена суставов колёс.
* **ros2_control.** Команды (`position`) только у `arm_*_joint`. Колёса и подвеска экспортируются
  как state-only интерфейсы, поэтому `/joint_states` полный и TF замкнут, а управляют ими
  только ArduPilot.
* **Контроллер.** `joint_trajectory_controller` с именем `arm_controller`: топик
  `/arm_controller/joint_trajectory`, экшен `/arm_controller/follow_joint_trajectory`.

### Проверка без симулятора

```bash
ros2 run thumper_arm verify_model --poses-file src/thumper_arm/config/arm_poses.yaml
```

Проверяет: корректность инерций, оси и пределы суставов, имена, используемые плагинами,
`arm_mount` fixed, запас устойчивости на опрокидывание (центр масс внутри опорного
многоугольника колёс не менее чем на 4 см) и отсутствие касаний руки с платформой (при трёх
состояниях подвески), землёй и собственными звеньями на тысячах поз внутри пределов суставов,
а также на переходах между позами из `arm_poses.yaml`. Пределы суставов руки (плечо
−0.3…1.4, локоть −0.4…1.4, запястья ±1.6/±1.2) выбраны так, чтобы эти проверки проходили.

## Устранение неполадок

* `libArduPilotPlugin.so not found` в логе launch — не собран `3rdparty/ardupilot_gazebo`.
* Контроллеры не поднимаются после аварийной остановки — остановите `ros2 daemon stop` и
  удалите `/dev/shm/fastrtps*`.
* `lock_step=1`: после подключения SITL Gazebo идёт в темпе SITL; до подключения симуляция
  работает (медленнее реального времени), поэтому контроллеры успевают подняться. Если остановить
  SITL при подключённом плагине, симуляция может «замереть» до его возобновления — перезапустите
  стенд. Аргумент `lock_step:=0` отключает этот режим.

## Демонстрация

Видео `demo.mp4`: платформа едет по командам из MAVProxy (`mode MANUAL`, `arm throttle`,
`rc 3 1600`, `rc 1 1420`), одновременно рука проходит последовательность `demo`
через `/arm_controller/follow_joint_trajectory`.
