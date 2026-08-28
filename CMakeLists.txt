cmake_minimum_required(VERSION 3.10)
project(ekf_sensor_fusion)

# C++17 standardini aktif ediyoruz
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# include klasorunu derleyiciye tanitiyoruz
include_directories(include)

# ekf_demo adinda bir calistirilabilir dosya (.exe) uretiyoruz
add_executable(ekf_demo
    src/main.cpp
    src/ekf.cpp
)