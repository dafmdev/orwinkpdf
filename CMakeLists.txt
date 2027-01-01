cmake_minimum_required(VERSION 3.20)
project(orwinkpdf VERSION 0.3.0 LANGUAGES CXX)

option(ORWINK_NATIVE "Optimize for host CPU (-march=native / -mcpu=apple-m1)" ON)
option(ORWINK_LTO "Enable Link-Time Optimization (IPO/LTO) in Release builds" ON)
option(ORWINK_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

find_package(Threads REQUIRED)

set(ORWINK_SOURCES
    src/cmap_tables.cpp
    src/codec_ccitt.cpp
    src/codec_jbig2.cpp
    src/codec_jpeg.cpp
    src/codec_jpx.cpp
    src/color.cpp
    src/comp.cpp
    src/crypt.cpp
    src/filters.cpp
    src/pinflate.cpp
    src/font.cpp
    src/font_tables.cpp
    src/sysfont.cpp
    src/main.cpp
    src/pdf.cpp
    src/psfn.cpp
    src/raster.cpp
    src/render.cpp
    src/shading.cpp
)

add_executable(orwinkpdf ${ORWINK_SOURCES})

set_target_properties(orwinkpdf PROPERTIES
    CXX_STANDARD 23
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)

target_link_libraries(orwinkpdf PRIVATE Threads::Threads)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    if(NOT ORWINK_SANITIZE)
        target_compile_options(orwinkpdf PRIVATE
            $<$<NOT:$<CONFIG:Debug>>:-O3>
        )
    endif()
    if(ORWINK_NATIVE AND NOT ORWINK_SANITIZE)
        if(CMAKE_SYSTEM_PROCESSOR MATCHES "arm64|aarch64|ARM64")
            if(APPLE)
                target_compile_options(orwinkpdf PRIVATE -mcpu=apple-m1)
            else()
                target_compile_options(orwinkpdf PRIVATE -mcpu=native)
            endif()
        elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64")
            target_compile_options(orwinkpdf PRIVATE -march=native)
        endif()
    endif()
    if(ORWINK_SANITIZE)
        target_compile_options(orwinkpdf PRIVATE -O2 -g -fno-omit-frame-pointer -fsanitize=address,undefined)
        target_link_options(orwinkpdf PRIVATE -fsanitize=address,undefined)
    elseif(ORWINK_LTO)
        include(CheckIPOSupported)
        check_ipo_supported(RESULT _ipo_ok OUTPUT _ipo_err)
        if(_ipo_ok)
            set_property(TARGET orwinkpdf PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
        endif()
    endif()
endif()
