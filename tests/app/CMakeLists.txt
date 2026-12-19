# SPDX-License-Identifier: Apache-2.0
#
# ztest suite for src/main.c on native_sim. It builds the app's own main.c,
# with the app's prj.conf and boards/native_sim.{conf,overlay}, plus test.conf.

cmake_minimum_required(VERSION 3.28.0)

set(APP_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)

# Take prj.conf and boards/<board>.{conf,overlay} from the app, not from here
set(APPLICATION_CONFIG_DIR ${APP_ROOT})
list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/test.conf)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cg2271_tests)

target_sources(app PRIVATE src/test_car.c ${APP_ROOT}/src/main.c)

# ztest owns main(). main.c is compiled as is, with its main() renamed to
# car_main(); the test suite calls it once, as the kernel would.
set_source_files_properties(${APP_ROOT}/src/main.c PROPERTIES COMPILE_DEFINITIONS main=car_main)
