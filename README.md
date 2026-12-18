# Мобильный манипулятор в Gazebo

[![Проверка симуляции](https://github.com/proooooogiba/mobile-manipulator-lab/actions/workflows/lab.yml/badge.svg)](https://github.com/proooooogiba/mobile-manipulator-lab/actions/workflows/lab.yml)

Шестиколёсная платформа движется по командам MAVProxy, пока ROS 2 управляет шестью осями манипулятора. Gazebo рассчитывает движение робота. RViz2 показывает положение звеньев, оси TF и след платформы.

[**Скачать демонстрацию в MP4**](https://raw.githubusercontent.com/proooooogiba/mobile-manipulator-lab/main/demo/demo.mp4) · [Сценарий защиты и результаты](demo/README.md) · [Телеметрия](demo/telemetry.csv)

[![Запись RViz2 с командами MAVProxy, данными одометрии и углами суставов](demo/preview.gif)](demo/demo.mp4)

## Как запустить

Для локальной установки нужна **Ubuntu 22.04 x86-64** с репозиторием Universe, Git, curl и sudo. Стенд использует ROS 2 Humble, Gazebo Harmonic, ArduRover SITL 4.7.3 и MAVProxy 1.8.71. На macOS или Windows можно [запустить проверку на GitHub](https://github.com/proooooogiba/mobile-manipulator-lab/actions/workflows/lab.yml) через **Run workflow**. В архиве `lab` будут видео, журналы и измерения.

```bash
git clone https://github.com/proooooogiba/mobile-manipulator-lab.git
cd mobile-manipulator-lab
./tools/install.sh
source /opt/ros/humble/setup.bash
colcon build
./demo.sh
```

Команды выполняются в Bash из корня репозитория. Установщик добавляет источники ROS и OSRF, ставит пакеты через APT и собирает только `ArduPilotPlugin`. Бинарный файл Rover, плагин и окружение MAVProxy находятся в `.deps/` и исключены из сборки colcon. Установщик рассчитан на чистую систему. Если уже установлен мост для Fortress, пакет `ros-humble-ros-gzharmonic-bridge` может с ним конфликтовать. В этом случае подойдёт отдельная Ubuntu или GitHub Actions. Установщик запрещает APT удалять пакеты.

`./demo.sh` запускает Gazebo, мост, `robot_state_publisher` и RViz2. После появления одометрии, суставов и трансформации `odom → tool` скрипт запускает `./sitl-start.sh`. Он ждёт готовности автопилота и подтверждения `ARMED`. Обычно калибровка занимает около полуминуты. Затем робот выполняет 13-секундную траекторию, останавливается и получает `disarm`. Окна закроются автоматически.

| Команда | Что запускается |
| --- | --- |
| `./demo.sh gui:=false` | Автоматический проезд с RViz2 и сервером Gazebo без графического окна |
| `./demo.sh gui:=false rviz:=false` | Тот же сценарий без графики, с проверкой телеметрии |
| `./start.sh` | Только симуляция, мост и визуализация для ручного управления |

## Ручное управление

Откройте три терминала в корне репозитория. Не запускайте автоматический проезд одновременно с ручным. В первом терминале выполните `./start.sh`. Когда в RViz2 появится робот, во втором запустите `./sitl-start.sh`. Дождитесь сообщений `ArduPilot Ready` и `EKF3 IMU0 origin set`.

В консоли MAVProxy введите команды по одной.

```text
mode MANUAL
rc 1 1500
rc 3 1500
arm throttle
```

Если автопилот сообщает `Gyros inconsistent`, дождитесь окончания калибровки и повторите `arm throttle`. После подтверждения `ARMED` задайте `rc 3 1630`. Для поворота введите `rc 1 1820`, через пару секунд верните `rc 1 1500`.

Пока база движется, в третьем терминале запустите траекторию руки.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 run mobile_manipulator arm_demo --ros-args -p use_sim_time:=true
```

Для остановки в MAVProxy введите `rc 3 1500`, `rc 1 1500`, затем `disarm`. Остановите процессы сочетанием Ctrl+C. Каждый запуск SITL сбрасывает параметры симулятора в каталоге `run/sitl/` и загружает [wildthumper.parm](wildthumper.parm).

Для проверки одной оси в третьем терминале с подключённым окружением ROS 2 выполните

```bash
ros2 topic pub --once /arm/shoulder/cmd std_msgs/msg/Float64 '{data: 0.35}'
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo odom tool
```

## Модель и управление

- В [общем Xacro](src/mobile_manipulator/urdf/robot.urdf.xacro) собраны шасси с бортовым поворотом и компактная рука с шестью вращательными суставами по схеме PUMA. Геометрия задана примитивами. Размеры и массы выбраны для мобильного стенда. Пальцы захвата закреплены неподвижно.
- Основание руки связано с `base_link` неподвижным суставом `arm_mount` на высоте 0,20 м от пола. Для этого соединения при преобразовании в SDF сохранён тип `fixed`. Единственное звено без массы, `base_footprint`, задаёт систему координат на уровне пола.
- MAVProxy передаёт RC1 и RC3 в Rover по MAVLink. Контроллер смешивает руль и газ в выходы SERVO1 и SERVO3. Через JSON по UDP 9002 плагин получает каналы 0 и 2 для трёх колёс каждого борта. При радиусе 0,09 м коэффициент 32 даёт до 1,44 м/с без проскальзывания.
- ROS 2 передаёт углы в радианах в `/arm/<ось>/cmd` сообщениями `std_msgs/msg/Float64`. У каждой оси свой `JointPositionController` с ограничением скорости 1,2 рад/с. Каналы колёс этим контроллерам недоступны. [Сценарий](src/mobile_manipulator/scripts/motion.py) задаёт углы и плавную интерполяцию между позами.
- [Launch-файл](src/mobile_manipulator/launch/lab.launch.py) передаёт одну модель в Gazebo и `robot_state_publisher`. Мост передаёт из симуляции `/clock`, `/joint_states`, `/odom` и трансформацию `odom → base_footprint`. Остальное дерево TF строится из URDF и измеренных углов. Узлы используют время симуляции. Одометрия получена из положения модели в Gazebo.

| Ось | Назначение | Диапазон, рад |
| --- | --- | --- |
| `waist` | Поворот основания | −2,75 … 2,75 |
| `shoulder` | Наклон плеча | −0,58 … 0,58 |
| `elbow` | Сгибание локтя | −1,00 … 0,38 |
| `wrist_roll` | Вращение предплечья | −2,90 … 2,90 |
| `wrist_pitch` | Наклон кисти | −1,25 … 1,25 |
| `tool_roll` | Поворот инструмента | −3,00 … 3,00 |

## Проверки

```bash
source /opt/ros/humble/setup.bash
colcon test
colcon test-result --verbose
./demo.sh gui:=false rviz:=false
.deps/mav/bin/python tools/check_mavlink.py
```

[Тесты модели](src/mobile_manipulator/test/test_model.py) проверяют дерево, каналы управления, тензоры инерции, стык с площадкой и зазоры. Автоматический проезд дополнительно проверяет одновременное движение, наклон, остановку и возврат руки в исходную позу. Журналы находятся в `run/launch.log`, `run/console.log` и `run/sitl/rover.log`. Команда `python3 tools/check_run.py demo/telemetry.csv` пересчитает результаты опубликованного проезда без запуска ROS.

## Исходные материалы

Взяты настройки [учебного проекта asmaslov/ros2_ws](https://github.com/asmaslov/ros2_ws/tree/1272d3ba9aa9325b5fa7db937400a5adbce5dc6e). Файл [wildthumper.parm](https://github.com/asmaslov/ros2_ws/blob/1272d3ba9aa9325b5fa7db937400a5adbce5dc6e/wildthumper.parm) сохранён без изменений. Скрипт запуска вызывает Rover в режиме JSON и MAVProxy напрямую. Ревизия [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo/tree/f116b03552d05c8d0b0bed5ed67033a1183121d1) совпадает с учебным проектом. [Rover SITL](https://firmware.ardupilot.org/Rover/stable-4.7.3/SITL_x86_64_linux_gnu/) загружается с сервера ArduPilot и проверяется по SHA-256.
