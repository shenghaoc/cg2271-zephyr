# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

set(BOARD frdm_kl25z)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cg2271_mini_project)

target_sources(app PRIVATE src/main.c)

# native_sim only: FFF globals for the fake PWM driver
if(CONFIG_PWM_FAKE)
  target_sources(app PRIVATE boards/native_sim_fff.c)
endif()
