cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32s3_audio_dsp)
idf_build_set_property(COMPILE_OPTIONS "-Wno-error" APPEND)




