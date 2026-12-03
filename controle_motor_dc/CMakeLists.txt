# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.22)

# Compila apenas o 'main' e os componentes listados no REQUIRES do main/CMakeLists.txt
set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(controle_motor_dc)
