# Copyright 2024 Khalil Estell
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.20)

project(demos LANGUAGES CXX)

libhal_build_demos(

DEMOS
  adc1283_demo
  blinker_demo
  mp6500_demo
  can_demo
  color_sensor_demo
  damiao_motor_demo
  h_bridge_demo
  led_strip_demo
  nhd0420d3z_demo
  perseus_demo
  perseus_serial_demo
  pressure_sensor_demo
  scd40_demo
  serial_commands_demo
  soil_sensor_demo
  tla2528_analog_input_demo

INCLUDES
  include
  .

SOURCES
    src/mp6500.cpp
    src/serial_commands.cpp
    src/adc1283.cpp
    src/adc1283_adapters.cpp
    src/clamped_servo.cpp
    src/color_sensor_opt4048.cpp
    src/damiao_motor.cpp
    src/h_bridge.cpp
    src/mq4.cpp
    src/nhd0420d3z.cpp
    src/pressure_sensor_bme680.cpp
    src/perseus_bldc.cpp
    src/scd40.cpp
    src/serial_commands.cpp
    src/sk9822.cpp
    src/soil_sensor_sht21.cpp
    src/tla2528.cpp
    src/tla2528_adapters.cpp

    PACKAGES
    #Template for importing libhal packages is "libhal-__device__"
    #replace "__device__" with the libhal device you wish to import
    #ex: to import from https://github.com/libhal/libhal-rmd the next line would be "libhal-rmd"

    LINK_LIBRARIES
    #Template for linking libhal namespaces is "libhal::__device__"
    #replace "__device__" with the libhal device you wish to import
    #ex: to import from https://github.com/libhal/libhal-rmd the next line would be "libhal::rmd"
)
