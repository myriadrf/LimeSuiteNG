# Install-time script: unloads and uninstalls kernel modules that the module being installed replaces.
#
# Input: REMOVE_KMOD_NAMES, the list of module names.
#
# For each module it:
# - unloads it, if it is loaded (fails the install if it can't, the old module would keep the devices bound),
# - removes every version of it from the DKMS tree,
# - deletes the module files installed without DKMS (/lib/modules/*/{extra,updates}/<name>.ko) and its sources
#   (/usr/src/<name>-*).
#
# Nothing is done when installing into a DESTDIR (packaging), the running system is not the target then.

if(NOT "$ENV{DESTDIR}" STREQUAL "")
    return()
endif()

find_program(REMOVE_KMOD_DKMS NAMES dkms)
set(REMOVE_KMOD_RELEASES "")

foreach(KMOD ${REMOVE_KMOD_NAMES})
    # unload
    if(EXISTS "/sys/module/${KMOD}")
        message(STATUS "Unload replaced kernel module: ${KMOD}")
        execute_process(COMMAND rmmod ${KMOD} RESULT_VARIABLE RET_CODE COMMAND_ECHO STDOUT)
        if(NOT RET_CODE EQUAL 0)
            message(
                FATAL_ERROR
                    "Failed to unload kernel module ${KMOD}, which limepcie replaces."
                    " Close the programs that use the device and unload the modules that depend on it"
                    " (lsmod | grep ${KMOD}), then install again.")
        endif()
    endif()

    # uninstall from DKMS
    if(REMOVE_KMOD_DKMS)
        execute_process(
            COMMAND ${REMOVE_KMOD_DKMS} status -m ${KMOD}
            OUTPUT_VARIABLE DKMS_STATUS
            ERROR_QUIET)
        # lines look like "<name>/<version>, <kernel>, <arch>: installed" (or "<name>, <version>, ..." in older dkms)
        string(REGEX MATCHALL "${KMOD}[/,] *[^,:\n]+" DKMS_ENTRIES "${DKMS_STATUS}")
        set(DKMS_VERSIONS "")
        foreach(ENTRY ${DKMS_ENTRIES})
            string(REGEX REPLACE "^${KMOD}[/,] *" "" VERSION "${ENTRY}")
            string(STRIP "${VERSION}" VERSION)
            list(APPEND DKMS_VERSIONS "${VERSION}")
        endforeach()
        list(REMOVE_DUPLICATES DKMS_VERSIONS)
        foreach(VERSION ${DKMS_VERSIONS})
            message(STATUS "Remove replaced kernel module from DKMS: ${KMOD}/${VERSION}")
            # dkms regenerates the module dependencies itself
            execute_process(COMMAND ${REMOVE_KMOD_DKMS} remove -m ${KMOD} -v ${VERSION} --all COMMAND_ECHO STDOUT)
        endforeach()
    endif()

    # remove files installed without DKMS
    file(GLOB KMOD_FILES "/lib/modules/*/extra/${KMOD}.ko" "/lib/modules/*/updates/${KMOD}.ko")
    foreach(PATH ${KMOD_FILES})
        message(STATUS "Remove replaced kernel module: ${PATH}")
        file(REMOVE "${PATH}")
        string(REGEX REPLACE "^/lib/modules/([^/]+)/.*" "\\1" RELEASE "${PATH}")
        list(APPEND REMOVE_KMOD_RELEASES "${RELEASE}")
    endforeach()
    file(
        GLOB KMOD_SOURCES
        LIST_DIRECTORIES TRUE
        "/usr/src/${KMOD}-*")
    foreach(PATH ${KMOD_SOURCES})
        message(STATUS "Remove replaced kernel module sources: ${PATH}")
        file(REMOVE_RECURSE "${PATH}")
    endforeach()
endforeach()

# regenerate the module dependencies of the kernels whose module trees changed
list(REMOVE_DUPLICATES REMOVE_KMOD_RELEASES)
foreach(RELEASE ${REMOVE_KMOD_RELEASES})
    execute_process(COMMAND depmod ${RELEASE})
endforeach()
