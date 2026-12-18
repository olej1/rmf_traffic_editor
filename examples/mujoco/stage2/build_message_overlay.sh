#!/usr/bin/env bash
# Суть: собрать ROS-интерфейсы на ARM64 по тем же схемам, что использует образ демо.
set -euo pipefail

# На стандартный вход приходит tar-архив с определениями сообщений и сервисов
# из контейнера Open-RMF. В архиве текстовые схемы, пригодные для сборки на ARM64.
overlay=/tmp/rmf-interface-overlay
package="$overlay/src/rmf_fleet_msgs"
mkdir -p "$package"
tar -xf - -C "$package"
# CMake берёт файлы .msg и .srv, а rosidl генерирует код для обмена по этим схемам.
cat > "$package/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(rmf_fleet_msgs)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
file(GLOB interfaces RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" "msg/*.msg" "srv/*.srv")
rosidl_generate_interfaces(${PROJECT_NAME} ${interfaces} DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE

cd "$overlay"
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
# **СОБИРАЕМ ТОЧНО ТЕ ЖЕ СООБЩЕНИЯ ДЛЯ ARM64**
# Собираем только библиотеку сообщений. При запуске моста подключаем
# install/local_setup.bash, чтобы ROS выбрал её вместо системной версии.
colcon build --merge-install --packages-select rmf_fleet_msgs --cmake-args -DBUILD_TESTING=OFF
