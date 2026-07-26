set(queue "${simulator}" "${flight_software}")
set(dependencies)

while(queue)
    list(POP_FRONT queue binary)
    execute_process(
        COMMAND "${runtime_directory}/objdump.exe" -p "${binary}"
        OUTPUT_VARIABLE metadata
        COMMAND_ERROR_IS_FATAL ANY
    )
    string(REGEX MATCHALL "DLL Name: [^\r\n]+" names "${metadata}")
    foreach(name IN LISTS names)
        string(REPLACE "DLL Name: " "" name "${name}")
        set(dependency "${runtime_directory}/${name}")
        if(EXISTS "${dependency}" AND NOT name IN_LIST dependencies)
            list(APPEND dependencies "${name}")
            list(APPEND queue "${dependency}")
        endif()
    endforeach()
endwhile()

foreach(name IN LISTS dependencies)
    file(COPY_FILE "${runtime_directory}/${name}" "${destination}/${name}" ONLY_IF_DIFFERENT)
endforeach()
