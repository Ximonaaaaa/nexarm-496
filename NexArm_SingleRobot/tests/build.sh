#!/bin/sh
set -eu
cd "$(dirname "$0")"
c++ -std=gnu++11 -Wall -Wextra -I stubs -I ../Nex_Arm harness.cpp \
 ../Nex_Arm/Robot_Arm.cpp ../Nex_Arm/HX_30HM.cpp ../Nex_Arm/CommProtocol.cpp \
 ../Nex_Arm/Motor_I2C.cpp -o "$1"
