cmake_minimum_required(VERSION 3.13)
project(rtl_fm2stream C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)

option(WITH_RTLSDR "Build the RTL-SDR source (needs librtlsdr)" ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(FLAC REQUIRED flac)
find_package(Threads REQUIRED)

set(SOURCES
  src/main.c src/log.c src/fir.c src/devices.c src/source_file.c
  src/channel.c src/cancel.c src/track.c src/demod.c src/stereo.c src/side.c src/agc.c src/rds.c src/spectrum.c src/scan.c
  src/flacenc.c src/broadcast.c src/http.c src/json.c src/station.c src/af.c src/compare.c src/fft.c src/watchdog.c)

if(WITH_RTLSDR)
  pkg_check_modules(RTLSDR REQUIRED librtlsdr)
  list(APPEND SOURCES src/source_rtlsdr.c)
  add_compile_definitions(WITH_RTLSDR=1)
endif()

# the filter loops in the DSP files vectorise with -O3 (NEON on the Pi); the reductions need -ffast-math
set_source_files_properties(src/channel.c src/cancel.c src/track.c src/fir.c src/demod.c src/stereo.c src/side.c src/rds.c src/agc.c src/spectrum.c src/fft.c src/compare.c
  PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math")

# the status page is embedded as a byte array
file(READ src/page.html PAGE_HEX HEX)
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," PAGE_ARRAY "${PAGE_HEX}")
file(WRITE ${CMAKE_BINARY_DIR}/page.h "static const char page_html[] = {${PAGE_ARRAY} 0x00};\n")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/page.html)
include_directories(${CMAKE_BINARY_DIR})

add_executable(rtl_fm2stream ${SOURCES})
target_include_directories(rtl_fm2stream PRIVATE ${FLAC_INCLUDE_DIRS} ${RTLSDR_INCLUDE_DIRS})
target_link_libraries(rtl_fm2stream ${FLAC_LIBRARIES} ${RTLSDR_LIBRARIES} Threads::Threads m)
target_link_directories(rtl_fm2stream PRIVATE ${FLAC_LIBRARY_DIRS} ${RTLSDR_LIBRARY_DIRS})

install(TARGETS rtl_fm2stream RUNTIME DESTINATION bin)
