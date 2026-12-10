cmake_minimum_required(VERSION 3.8)
project(AKmode)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(
  include
  src
)

# src/ にファイルがあるノードだけをビルドする (置いていないものは無視される)
#   ak_gamepad_node        : PS4コントローラで操作
#   ak_example_node        : コードでモードを切り替える使用例 (1台)
#   ak_multi               : 複数モータを別モードで同時に動かす使用例
#   ak_main                : ak::Driver で自作ノードを作る完成例 (PS4で速度操作)
set(AK_NODES
  ak_gamepad_node
  ak_main
  ak_example_node
  ak_multi
)
set(AK_BUILT_NODES "")
foreach(node ${AK_NODES})
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/src/${node}.cpp)
    add_executable(${node} src/${node}.cpp)
    ament_target_dependencies(${node} rclcpp sensor_msgs std_msgs)
    list(APPEND AK_BUILT_NODES ${node})
  else()
    message(STATUS "skip: src/${node}.cpp が無いためビルドしません")
  endif()
endforeach()

if(AK_BUILT_NODES)
  install(TARGETS ${AK_BUILT_NODES}
    DESTINATION lib/${PROJECT_NAME})
endif()

# 設定ファイルと launch ファイルをインストール (フォルダがあるときだけ)
foreach(dir config launch)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${dir})
    install(DIRECTORY ${dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
