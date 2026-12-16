if(WIN32)
    target_sources(
        limesuiteng
        PRIVATE SerialPort_windows.cpp)
    target_link_libraries(limesuiteng PRIVATE setupapi cfgmgr32)
else()
    target_sources(
        limesuiteng
        PRIVATE SerialPort_posix.cpp)
endif()
