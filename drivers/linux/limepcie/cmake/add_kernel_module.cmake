# Setup target for local build and install of kernel module

set(KMOD_CMAKE_DIR "${CMAKE_CURRENT_LIST_DIR}")

function(add_kernel_module)
    set(oneValueArgs NAME VERSION GITHASH KERNEL_RELEASE ARCH)
    set(multiValueArgs SOURCES INCLUDES CONFIGURED_FILES)
    cmake_parse_arguments("KMOD" "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

    if(NOT KMOD_NAME)
        message(FATAL_ERROR "Expected kernel module name")
    endif()

    # decided once at the drivers/linux level, shared by all driver modules
    get_property(KMOD_KERNEL_RELEASE GLOBAL PROPERTY KMOD_KERNEL_RELEASE)
    get_property(KMOD_KERNEL_AUTODETECTED GLOBAL PROPERTY KMOD_KERNEL_AUTODETECTED)
    if(NOT KMOD_KERNEL_RELEASE)
        message(FATAL_ERROR "resolve_kernel_release() must be called before add_kernel_module()")
    endif()

    # Get architecture
    if(NOT KMOD_ARCH)
        execute_process(
            COMMAND uname -m
            OUTPUT_VARIABLE KMOD_ARCH
            OUTPUT_STRIP_TRAILING_WHITESPACE)
        # ARCH might be 'aarch64', but the linux lib directories might be named 'arm64'
        if(${KMOD_ARCH} STREQUAL "aarch64" AND NOT EXISTS ${KERNEL_SOURCE_DIR}/arch/${KMOD_ARCH})
            set(KMOD_ARCH "arm64")
        endif()
    endif()

    # where Kbuild file will be placed
    set(KBUILD_FILE_DIR "${CMAKE_CURRENT_BINARY_DIR}/${KMOD_NAME}-${PROJECT_VERSION}")

    # Kbuild takes M= as a make word list and pastes it unquoted into shell commands, so a module directory with
    # whitespace, ':' or shell metacharacters fails late with a cryptic error ("building multiple external modules is
    # not supported", "Syntax error: "(" unexpected"). Only the build directory matters, the sources are copied there.
    string(REGEX MATCH "[ \t\r\n:;()|&<>$%\"'`\\]" KBUILD_BAD_CHAR "${KBUILD_FILE_DIR}")
    if(KBUILD_BAD_CHAR)
        message(
            FATAL_ERROR
                "The kernel module (${KMOD_NAME}) can't be built in\n  ${CMAKE_BINARY_DIR}\n"
                "because the path contains '${KBUILD_BAD_CHAR}': Linux kbuild doesn't support whitespace or any of "
                ":;()|&<>$%\"'`\\ in the module path.\n"
                "Rename the directory, use a build directory with a plain path (cmake -B /path/without/spaces ...), "
                "or configure with -DBUILD_DRIVERS=OFF to skip the kernel drivers.")
    endif()

    # Generate the Kbuild file through cmake. Include paths are relative to the module's source directory, $(src), so
    # that the Kbuild file also works when the sources are copied elsewhere (DKMS).
    set(KBUILD_INCLUDE_DIR_FLAGS "-I$(src)")
    foreach(dir ${KMOD_INCLUDES})
        string(APPEND KBUILD_INCLUDE_DIR_FLAGS " -I$(src)/${dir}")
    endforeach()

    set(MODULE_KOBJECT ${KBUILD_FILE_DIR}/${KMOD_NAME}.ko)
    set(KERNEL_SOURCE_DIR /lib/modules/${KMOD_KERNEL_RELEASE}/build)
    if(KMOD_KERNEL_AUTODETECTED)
        # Native build for the running kernel; kbuild detects ARCH on its own.
        set(KBUILD_CMD $(MAKE) -C ${KERNEL_SOURCE_DIR} M=${KBUILD_FILE_DIR} modules)
        set(KBUILD_CLEAN_CMD $(MAKE) -C ${KERNEL_SOURCE_DIR} M=${KBUILD_FILE_DIR} clean)
    else()
        set(KBUILD_CMD
            $(MAKE)
            -C
            ${KERNEL_SOURCE_DIR}
            ARCH=${KMOD_ARCH}
            # Informs kbuild that an external module is being built.
            # The value given to "M" is the absolute path of the directory where the external module (kbuild file) is located.
            M=${KBUILD_FILE_DIR}
            modules)

        set(KBUILD_CLEAN_CMD $(MAKE) -C ${KERNEL_SOURCE_DIR} ARCH=${KMOD_ARCH} M=${KBUILD_FILE_DIR} clean)
    endif()

    # set(MODULE_SOURCE_TARBALL "${CMAKE_CURRENT_BINARY_DIR}/${KMOD_NAME}.tar.gz")
    # set(MAKE_SOURCE_TARBALL ${CMAKE_COMMAND} -E tar "cfvz" "${MODULE_SOURCE_TARBALL}" "${KBUILD_FILE_DIR}")
    string(TOUPPER ${KMOD_NAME} UPPERCASE_NAME)
    if (NOT ${UPPERCASE_NAME}_DKMS)
        add_custom_target(${KMOD_NAME} ALL DEPENDS ${MODULE_KOBJECT})
    else()
        add_custom_target(${KMOD_NAME} DEPENDS ${MODULE_KOBJECT})
    endif()

    # add_custom_command(TARGET ${KMOD_NAME}
    #     PRE_BUILD
    #     COMMAND ${KBUILD_CLEAN_CMD}
    #     WORKING_DIRECTORY ${KBUILD_FILE_DIR}
    #     DEPENDS ${CMAKE_CURRENT_LIST_DIR} # rebuild if anything changes in the source dir
    #     VERBATIM
    #     COMMENT "Clean module (${KMOD_NAME}) in dir: ${KBUILD_FILE_DIR}")

    # add_custom_command(
    #     OUTPUT ${MODULE_SOURCE_TARBALL}
    #     BYPRODUCTS ${MODULE_SOURCE_TARBALL}
    #     COMMAND ${KBUILD_CLEAN_CMD}
    #     COMMAND ${MAKE_SOURCE_TARBALL}
    #     WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    #     DEPENDS ${CMAKE_CURRENT_LIST_DIR} # rebuild if anything changes in the source dir
    #     VERBATIM
    #     COMMENT "Generate kernel module tarball ${CMAKE_CURRENT_BINARY_DIR}/${MODULE_SOURCE_TARBALL}")
    # add_custom_target(${KMOD_NAME}-tarball ALL DEPENDS ${MODULE_SOURCE_TARBALL})

    set(MODULE_BUILD_DEPS ${KMOD_SOURCES})
    if(KMOD_KERNEL_AUTODETECTED)
        # the shared stamp file is refreshed when the running kernel changes,
        # and triggers the module rebuild for the new kernel
        get_property(KERNEL_RELEASE_STAMP GLOBAL PROPERTY KMOD_KERNEL_RELEASE_STAMP)
        list(APPEND MODULE_BUILD_DEPS ${KERNEL_RELEASE_STAMP} kernel-release-stamp)
    endif()

    add_custom_command(
        OUTPUT ${MODULE_KOBJECT}
        COMMAND ${KBUILD_CLEAN_CMD}
        COMMAND ${KBUILD_CMD}
        WORKING_DIRECTORY ${KBUILD_FILE_DIR}
        DEPENDS ${MODULE_BUILD_DEPS} ${KMOD_CONFIGURED_FILES} # rebuild if sources or generated files (version.h) change
        VERBATIM
        COMMENT "Building Linux kernel module (${KMOD_NAME}) in dir: ${KBUILD_FILE_DIR}")

    set_target_properties(${KMOD_NAME} PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${KBUILD_FILE_DIR})
    if(KMOD_VERSION)
        set_target_properties(${KMOD_NAME} PROPERTIES VERSION ${KMOD_VERSION})
    endif()

    # add external configured files to sources,so they get copied during install
    set_property(TARGET ${KMOD_NAME} APPEND PROPERTY SOURCES ${KMOD_CONFIGURED_FILES})

    # Copy all source files into build directory and compile there, as the Kbuild produces artifacts in tree
    foreach(SRC_FILENAME ${KMOD_SOURCES})
        configure_file(${SRC_FILENAME} ${KBUILD_FILE_DIR}/${SRC_FILENAME} COPYONLY)
    endforeach()
    set_property(TARGET ${KMOD_NAME} APPEND PROPERTY SOURCES ${KMOD_SOURCES})

    # Pick compilable source files
    string(REGEX MATCHALL "[^ ;]+[.]c" KERNEL_OBJECTS_RELATIVE_PATHS "${KMOD_SOURCES}")
    # Collect output object files that should be linked into single module
    string(REGEX REPLACE "[.]c[;]?" ".o " KERNEL_OBJECTS_RELATIVE_PATHS "${KERNEL_OBJECTS_RELATIVE_PATHS}")

    # Kernel modules consisting of multiple source files cannot have name that matches one of the source files
    list(FIND KMOD_SOURCES "${KMOD_NAME}.c" SRC_FILENAME_MATCHES)
    if(NOT ${SRC_FILENAME_MATCHES} EQUAL -1)
        message(FATAL_ERROR "Kernel module consisting of multiple files cannot have name that matches source filename")
    endif()

    # KBuild file to define flags and dependencies
    file(
        WRITE ${KBUILD_FILE_DIR}/Kbuild
        "ccflags-y += -Wno-declaration-after-statement
ccflags-y += -std=gnu11
ccflags-y += ${KBUILD_INCLUDE_DIR_FLAGS}
obj-m = ${KMOD_NAME}.o
${KMOD_NAME}-y := ${KERNEL_OBJECTS_RELATIVE_PATHS}
")

    # Simple MakeFile to build and clean. Makefile requires tabs for indendation
    file(
        WRITE ${KBUILD_FILE_DIR}/Makefile
        "
KERNEL_DIR ?= /lib/modules/`uname -r`/build
default:
\tmake -C $(KERNEL_DIR) M=$$PWD modules
install:
\tmake -C $(KERNEL_DIR) M=$$PWD INSTALL_MOD_DIR=extra modules_install
clean:
\tmake -C $(KERNEL_DIR) M=$$PWD clean
\trm -f *~
")
endfunction()

function(install_reload_kernel_module)
    set(oneValueArgs NAME)
    cmake_parse_arguments("MODPROBE_ARGS" "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

    # Remove previously active module
    install(
        CODE "
        # check if module is already installed
        message(STATUS \"Module info check: ${KMOD_INSTALL_NAME}\")
        execute_process(
                    COMMAND modinfo ${KMOD_INSTALL_NAME}
                    RESULT_VARIABLE RET_CODE
                    COMMAND_ECHO STDOUT
                    )
        if (NOT \${RET_CODE} EQUAL 0)
            message(FATAL_ERROR \"Module (${KMOD_INSTALL_NAME}) info not found.\")
        endif()

        message(STATUS \"Unload kernel module: ${KMOD_INSTALL_NAME}\")
        execute_process(
                    COMMAND modprobe -r ${KMOD_INSTALL_NAME}
                    RESULT_VARIABLE RET_CODE
                    COMMAND_ECHO STDOUT
                    )
        if (NOT \${RET_CODE} EQUAL 0)
            message(FATAL_ERROR \"Failed to remove kernel module: ${KMOD_INSTALL_NAME}\")
        endif()

        message(STATUS \"Load kernel module: ${KMOD_INSTALL_NAME}\")
        execute_process(
                    COMMAND modprobe -v ${KMOD_INSTALL_NAME} --first-time
                    RESULT_VARIABLE RET_CODE
                    COMMAND_ECHO STDOUT
                    )
        if (NOT \${RET_CODE} EQUAL 0)
            message(FATAL_ERROR \"Failed to insert kernel module: ${KMOD_INSTALL_NAME}\")
        endif()")
endfunction()

function(install_kernel_module_modprobe)
    set(oneValueArgs NAME)
    cmake_parse_arguments("KMOD_INSTALL" "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

    get_target_property(OBJECTS_DIR ${KMOD_INSTALL_NAME} LIBRARY_OUTPUT_DIRECTORY)
    get_property(KMOD_KERNEL_RELEASE GLOBAL PROPERTY KMOD_KERNEL_RELEASE)
    get_property(KMOD_KERNEL_AUTODETECTED GLOBAL PROPERTY KMOD_KERNEL_AUTODETECTED)
    get_property(KERNEL_RELEASE_STAMP GLOBAL PROPERTY KMOD_KERNEL_RELEASE_STAMP)
    if(KMOD_KERNEL_AUTODETECTED)
        # the module is built for the kernel that is running at build time, so the
        # install destination is resolved at install time as well, and a module
        # built for another kernel is refused instead of being installed broken
        install(
            CODE "
            execute_process(COMMAND uname -r OUTPUT_VARIABLE CURRENT_KERNEL_RELEASE OUTPUT_STRIP_TRAILING_WHITESPACE)
            if(EXISTS \"${KERNEL_RELEASE_STAMP}\")
                file(READ \"${KERNEL_RELEASE_STAMP}\" MODULE_KERNEL_RELEASE)
                string(STRIP \"\${MODULE_KERNEL_RELEASE}\" MODULE_KERNEL_RELEASE)
                if(NOT MODULE_KERNEL_RELEASE STREQUAL CURRENT_KERNEL_RELEASE)
                    message(FATAL_ERROR \"Module was built for kernel \${MODULE_KERNEL_RELEASE},\"
                        \" but the system now runs \${CURRENT_KERNEL_RELEASE}.\"
                        \" Run the build step again, it rebuilds the module for the current kernel, then install.\")
                endif()
            endif()
            file(INSTALL \"${OBJECTS_DIR}/${KMOD_INSTALL_NAME}.ko\" DESTINATION \"\$ENV{DESTDIR}/lib/modules/\${CURRENT_KERNEL_RELEASE}/extra\")")
        set(EXPECTED_LOAD_PATH "/lib/modules/\${CURRENT_KERNEL_RELEASE}/extra/${KMOD_INSTALL_NAME}.ko")
    else()
        install(FILES "${OBJECTS_DIR}/${KMOD_INSTALL_NAME}.ko" DESTINATION /lib/modules/${KMOD_KERNEL_RELEASE}/extra)
        set(EXPECTED_LOAD_PATH "/lib/modules/${KMOD_KERNEL_RELEASE}/extra/${KMOD_INSTALL_NAME}.ko")
    endif()

    # install source code
    set(MODULE_SRC_DESTINATION "/usr/src")
    install(DIRECTORY ${OBJECTS_DIR} DESTINATION ${MODULE_SRC_DESTINATION} FILES_MATCHING PATTERN "*.h")
    install(DIRECTORY ${OBJECTS_DIR} DESTINATION ${MODULE_SRC_DESTINATION} FILES_MATCHING PATTERN "*.c")
    install(DIRECTORY ${OBJECTS_DIR} DESTINATION ${MODULE_SRC_DESTINATION} FILES_MATCHING PATTERN "Kbuild")
    install(DIRECTORY ${OBJECTS_DIR} DESTINATION ${MODULE_SRC_DESTINATION} FILES_MATCHING PATTERN "Makefile")
    install(DIRECTORY ${OBJECTS_DIR} DESTINATION ${MODULE_SRC_DESTINATION} FILES_MATCHING PATTERN "*.conf")

    # Generate module dependencies, otherwise modprobe won't see the module
    install(CODE "execute_process(COMMAND sudo depmod)")

    # verify that this module will be loaded with modprobe
    get_target_property(MODULE_VERSION ${KMOD_INSTALL_NAME} VERSION)
    install(
        CODE "
        execute_process(
                    COMMAND modinfo -n ${KMOD_INSTALL_NAME}
                    RESULT_VARIABLE RET_CODE
                    OUTPUT_VARIABLE MODULE_PATH_INFO_IN_SYSTEM
                    )
        string(STRIP \${MODULE_PATH_INFO_IN_SYSTEM} MODULE_PATH_INFO_IN_SYSTEM_STRIP)
        if (NOT \${RET_CODE} EQUAL 0)
            message(FATAL_ERROR \"Module (${KMOD_INSTALL_NAME}) info not found.\")
        endif()
        string(COMPARE EQUAL \${MODULE_PATH_INFO_IN_SYSTEM_STRIP} ${EXPECTED_LOAD_PATH} MODULE_PATHS_MATCH)
        if (NOT \${MODULE_PATHS_MATCH})
            message(FATAL_ERROR
\"System will not load module that is currently being installed: (${EXPECTED_LOAD_PATH})
The system already has existing module with higher loading priority (\${MODULE_PATH_INFO_IN_SYSTEM_STRIP})
If it's DKMS module, you can uninstall it first:\n\t'sudo dkms uninstall -m ${KMOD_INSTALL_NAME} -v ${MODULE_VERSION}'
\")
        endif()
")
endfunction()

function(install_kernel_module_dkms)
    set(oneValueArgs NAME)
    cmake_parse_arguments("KMOD_INSTALL" "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

    get_target_property(OBJECTS_DIR ${KMOD_INSTALL_NAME} LIBRARY_OUTPUT_DIRECTORY)
    get_target_property(MODULE_VERSION ${KMOD_INSTALL_NAME} VERSION)

    install(
        CODE "
        message(STATUS \"Remove module from DKMS tree.\")
        execute_process(COMMAND sudo dkms remove -m ${KMOD_INSTALL_NAME} -v ${MODULE_VERSION})
        ")
    # If module name and version is not specified, and the directory contains dkms.conf file, it will copy the contents to /usr/src
    install(
        CODE "
        message(STATUS \"Add module to DKMS tree.\")
        execute_process(COMMAND sudo dkms add ${OBJECTS_DIR})")

    # install also builds if it wasn't built yet
    install(
        CODE "
        message(STATUS \"install module.\")
        execute_process(COMMAND sudo dkms install --force -m ${KMOD_INSTALL_NAME} -v ${MODULE_VERSION})")
endfunction()

# Unload and uninstall, at install time, kernel modules that the installed module replaces (see
# remove_kernel_modules.cmake). Call it before install_kernel_module(), install steps run in order.
function(install_remove_kernel_modules)
    set(multiValueArgs NAMES)
    cmake_parse_arguments("KMOD_REMOVE" "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

    install(CODE "set(REMOVE_KMOD_NAMES \"${KMOD_REMOVE_NAMES}\")")
    install(SCRIPT "${KMOD_CMAKE_DIR}/remove_kernel_modules.cmake")
endfunction()

function(install_kernel_module)
    set(oneValueArgs NAME DKMS RELOAD_MODULE)
    cmake_parse_arguments("KMOD_INSTALL" "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

    if(NOT KMOD_INSTALL_NAME)
        message(FATAL_ERROR "Expected kernel module name")
    endif()

    # verify if DKMS is available
    if(KMOD_INSTALL_DKMS)
        find_program(DKMS_EXECUTABLE NAMES dkms)
        if(NOT DKMS_EXECUTABLE)
            message(FATAL_ERROR "${KMOD_INSTALL_NAME} cannot install using dkms: dkms is not available")
        else()
            # 0 means success, so it's inverted
            execute_process(
                COMMAND ${DKMS_EXECUTABLE} --version
                RESULT_VARIABLE IS_DKMS_NOT_PRESENT
                OUTPUT_QUIET)
            if(IS_DKMS_NOT_PRESENT)
                message(FATAL_ERROR "${KMOD_INSTALL_NAME} cannot install using dkms: dkms is not available")
            endif()
        endif()
    endif()

    if(KMOD_INSTALL_DKMS)
        install_kernel_module_dkms(NAME ${KMOD_INSTALL_NAME} RELOAD_MODULE ${KMOD_INSTALL_RELOAD_MODULE})
    else()
        install_kernel_module_modprobe(NAME ${KMOD_INSTALL_NAME} RELOAD_MODULE ${KMOD_INSTALL_RELOAD_MODULE})
    endif()

    if(${KMOD_INSTALL_RELOAD_MODULE})
        install_reload_kernel_module(NAME ${KMOD_INSTALL_NAME})
    endif()
endfunction()
