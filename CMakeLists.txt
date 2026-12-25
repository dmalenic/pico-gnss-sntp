cmake_minimum_required(VERSION 3.15)

# Pull in PICO SDK (must be before project)
include("$ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake")
include("$ENV{PICO_EXTRAS_PATH}/external/pico_extras_import.cmake")

if (NOT PICO_SDK_VERSION VERSION_LESS "2.3.1")
    message(FATAL_ERROR "Raspberry Pi Pico SDK version 2.3.1 (or later) required. Your version is ${PICO_SDK_VERSION_STRING}")
endif()
message("Raspberry Pi Pico SDK version 2.3.1 (or later) required. Your version is ${PICO_SDK_VERSION_STRING}")


project(pico_lipo_shim C CXX ASM)


# Initialize the SDK
pico_sdk_init()


set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Default to Release build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()
message("Build type is ${CMAKE_BUILD_TYPE}")

add_compile_options(-Wall
        -Wno-format          # int != int32_t as far as the compiler is concerned because gcc has int32_t as long int
        -Wno-unused-function # we have some for the docs that aren't called
)
if (CMAKE_C_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-Wno-maybe-uninitialized)
endif()

pico_find_compiler(PICO_COMPILER_LD ${PICO_GCC_TRIPLE}-ld)


function(add_resource target file)
  get_filename_component(NAME ${ARGV1} NAME_WE)
  set(FILENAME ${ARGV1})

  add_custom_command(
    OUTPUT ${NAME}.o

    COMMAND ${CMAKE_COMMAND} -E copy
            ${CMAKE_CURRENT_SOURCE_DIR}/${FILENAME}
            ${CMAKE_CURRENT_BINARY_DIR}

    COMMAND ${PICO_COMPILER_LD} -r -b binary -o ${NAME}.o ${FILENAME}
    DEPENDS ${FILENAME}
  )

  target_sources(${ARGV0} PRIVATE ${NAME}.o)
endfunction(add_resource)


function(pico_set_math_option target)
  cmake_parse_arguments(PARSE_ARGV 1 math "pico;compiler;none" "" "")
  if (${math_pico})
    pico_set_float_implementation(${target} pico)
    pico_set_double_implementation(${target} pico)
  elseif (${math_compiler})
    pico_set_float_implementation(${target} compiler)
    pico_set_double_implementation(${target} compiler)
  elseif (${math_none})
    pico_set_float_implementation(${target} none)
    pico_set_double_implementation(${target} none)
  elseif ((PICO_BOARD STREQUAL "pico2") OR (PICO_BOARD STREQUAL "pico2_w"))
    pico_set_float_implementation(${target} pico_vfp)
    pico_set_double_implementation(${target} pico_dcp)
  else()
    pico_set_float_implementation(${target} pico)
    pico_set_double_implementation(${target} pico)
  endif()
endfunction()


function(target_pico_board target)
  cmake_parse_arguments(PARSE_ARGV 1 "visibility" "PRIVATE;PUBLIC;INTERFACE" "" "")
  if (visibility_PRIVATE)
    set(visibility "PRIVATE")
  elseif (visibility_PUBLIC)
    set(visibility "PUBLIC")
  elseif (visibility_INTERFACE)
    set(visibility "INTERFACE")
  endif()
  if(PICO_BOARD STREQUAL "pico_w")
    target_compile_definitions(${target} ${visibility} CURRENT_TARGET_PICO_W=1)
  elseif(PICO_BOARD STREQUAL "pico2_w")
    target_compile_definitions(${target} ${visibility} CURRENT_TARGET_PICO2_W=1)
  elseif(PICO_BOARD STREQUAL "pico2")
    target_compile_definitions(${target} ${visibility} CURRENT_TARGET_PICO2=1)
  else()
    target_compile_definitions(${target} ${visibility} CURRENT_TARGET_PICO=1)
  endif()
  ### Usage example:
  #
  # #if defined(CURRENT_TARGET_PICO_W)
  #   // Pico W specific code
  # #elif defined (CURRENT_TARGET_PICO2_W)
  #   // Pico2 W specific code
  # #elif defined (CURRENT_TARGET_PICO2)
  #   // Pico2 specific code
  # #else
  #   // Pico specific code
  # #endif
  #
  ###
endfunction()


include_directories(
  ${CMAKE_CURRENT_LIST_DIR}
)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Werror")


add_subdirectory(common)        # common code shared by multiple pimoroni boards and modules
add_subdirectory(drivers)       # hardware drivers for pimoroni boards and modules
add_subdirectory(libraries)     # libraries associated with hardware drivers
add_subdirectory(src)           # applications
