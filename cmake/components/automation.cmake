# Component: tether_automation
# Reusable industrial-automation infrastructure: POSIX serial plumbing,
# fieldbus/serial protocol codecs, duplex realtime images, and control
# transports.  Protocol code here must not depend on TetherPLC types.

set(TETHER_AUTOMATION_SOURCES
    ${TETHER_ROOT}/src/automation/PosixSerial.cpp
    ${TETHER_ROOT}/src/automation/LinuxCustomBaud.cpp
    ${TETHER_ROOT}/src/automation/profinet/Dcerpc.cpp
    ${TETHER_ROOT}/src/automation/profinet/PnioCm.cpp
)

set(_variants "")
if(TETHER_BUILD_SHARED_LIBS)
    add_library(tether_automation_shared SHARED ${TETHER_AUTOMATION_SOURCES})
    list(APPEND _variants tether_automation_shared)
endif()
if(TETHER_BUILD_STATIC_LIBS)
    add_library(tether_automation_static STATIC ${TETHER_AUTOMATION_SOURCES})
    list(APPEND _variants tether_automation_static)
endif()

foreach(_tgt IN LISTS _variants)
    target_include_directories(${_tgt}
        PUBLIC
            $<BUILD_INTERFACE:${TETHER_ROOT}/include>
            $<BUILD_INTERFACE:${TETHER_ROOT}/include/tether>
            $<INSTALL_INTERFACE:include>
            $<INSTALL_INTERFACE:include/tether>
        PRIVATE
            ${TETHER_ROOT}/src
    )
    target_link_libraries(${_tgt} PUBLIC tether_common Threads::Threads)
    set_target_properties(${_tgt} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        CXX_STANDARD 23
        CXX_STANDARD_REQUIRED ON
    )
endforeach()

if(TETHER_BUILD_SHARED_LIBS)
    add_library(tether_automation ALIAS tether_automation_shared)
    add_library(tether::automation ALIAS tether_automation_shared)
elseif(TETHER_BUILD_STATIC_LIBS)
    add_library(tether_automation ALIAS tether_automation_static)
    add_library(tether::automation ALIAS tether_automation_static)
endif()
set(TETHER_AUTOMATION_LIBRARY tether_automation)
set(TETHER_AUTOMATION_TARGETS ${_variants})
