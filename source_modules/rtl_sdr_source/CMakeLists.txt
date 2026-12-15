cmake_minimum_required(VERSION 3.13)
project(rtl_sdr_source)

file(GLOB SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

if (MSVC)
    # Prefer librtlsdr from vcpkg (vcpkg install rtlsdr:x64-windows); fall back to a PothosSDR install
    find_package(rtlsdr CONFIG QUIET)
    if (TARGET rtlsdr::rtlsdr)
        target_link_libraries(rtl_sdr_source PRIVATE rtlsdr::rtlsdr)
    else ()
        target_link_directories(rtl_sdr_source PRIVATE "C:/Program Files/PothosSDR/bin/")
        target_link_libraries(rtl_sdr_source PRIVATE rtlsdr)
    endif ()
elseif (ANDROID)
    target_link_libraries(rtl_sdr_source PUBLIC
        /sdr-kit/${ANDROID_ABI}/lib/libusb1.0.so
        /sdr-kit/${ANDROID_ABI}/lib/librtlsdr.so
    )
else (MSVC)
    find_package(PkgConfig)

    pkg_check_modules(LIBRTLSDR REQUIRED librtlsdr)
    pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

    target_include_directories(rtl_sdr_source PRIVATE ${LIBRTLSDR_INCLUDE_DIRS} ${LIBUSB_INCLUDE_DIRS})
    target_link_directories(rtl_sdr_source PRIVATE ${LIBRTLSDR_LIBRARY_DIRS} ${LIBUSB_LIBRARY_DIRS})
    target_link_libraries(rtl_sdr_source PRIVATE ${LIBRTLSDR_LIBRARIES} ${LIBUSB_LIBRARIES})
endif ()