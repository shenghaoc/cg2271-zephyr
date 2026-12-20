# SPDX-License-Identifier: Apache-2.0
#
# Drivability simulation around src/main.c on native_sim.  It builds the
# app's own main.c (main -> car_main), with the app's prj.conf and
# boards/native_sim.{conf,overlay}, plus test.conf.

cmake_minimum_required(VERSION 3.28.0)

set(APP_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)

# Take prj.conf and boards/<board>.{conf,overlay} from the app, not from here
set(APPLICATION_CONFIG_DIR ${APP_ROOT})
list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/test.conf)

# native_sim/native/64 uses board qualifiers, for which the app's
# boards/native_sim.* files are not picked up automatically.  Adding them
# explicitly keeps the 64-bit host build equivalent to the 32-bit CI build.
if(BOARD MATCHES "^native_sim/")
  list(APPEND EXTRA_CONF_FILE ${APP_ROOT}/boards/native_sim.conf)
  list(APPEND EXTRA_DTC_OVERLAY_FILE ${APP_ROOT}/boards/native_sim.overlay)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cg2271_drive_tests)

target_sources(app PRIVATE
  src/test_drive.c
  src/drive_config.c
  src/drive_model.c
  src/drive_courses.c
  ${APP_ROOT}/src/main.c
)

# ztest owns main(). main.c is compiled as is, with its main() renamed to
# car_main(); the test suite calls it once, as the kernel would.
set_source_files_properties(${APP_ROOT}/src/main.c PROPERTIES COMPILE_DEFINITIONS main=car_main)

# Test-only: observe the firmware's failed k_msgq_put(..., K_NO_WAIT) on the
# depth-1 coordMsg queue and prove a missing finish tone was a real drop.
target_link_options(app PUBLIC -Wl,--wrap=z_impl_k_msgq_put)

