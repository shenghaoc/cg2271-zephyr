# SPDX-License-Identifier: Apache-2.0
#
# ztest suite for src/main.c on native_sim. It builds the app's own main.c,
# with the app's prj.conf and boards/native_sim.{conf,overlay}, plus test.conf.

cmake_minimum_required(VERSION 3.28.0)

set(APP_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)

# Take prj.conf and boards/<board>.{conf,overlay} from the app, not from here
set(APPLICATION_CONFIG_DIR ${APP_ROOT})
list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/test.conf)

# Test-only boards (qemu_cortex_m0, for the stack report) live in tests/app/boards.
# BOARD may come with qualifiers (twister passes qemu_cortex_m0/nrf51822).
string(REGEX REPLACE "/.*" "" TEST_BOARD_NAME "${BOARD}")
if(EXISTS ${CMAKE_CURRENT_LIST_DIR}/boards/${TEST_BOARD_NAME}.conf)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/boards/${TEST_BOARD_NAME}.conf)
endif()
if(EXISTS ${CMAKE_CURRENT_LIST_DIR}/boards/${TEST_BOARD_NAME}.overlay)
  list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/boards/${TEST_BOARD_NAME}.overlay)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cg2271_tests)

target_sources(app PRIVATE src/test_car.c ${APP_ROOT}/src/main.c)

# ztest owns main(). main.c is compiled as is, with its main() renamed to
# car_main(); the test suite calls it once, as the kernel would.
set_source_files_properties(${APP_ROOT}/src/main.c PROPERTIES COMPILE_DEFINITIONS main=car_main)
