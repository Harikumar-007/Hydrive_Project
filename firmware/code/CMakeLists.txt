cmake_minimum_required(VERSION 3.10)

# Manually specify the paths if CMake cannot find them automatically
set(PAHO_MQTT_C_INCLUDE_DIR /usr/local/include)
set(PAHO_MQTT_C_LIB /usr/local/lib/libpaho-mqtt3as.so)
set(PAHO_MQTT_CPP_INCLUDE_DIR /usr/local/include)
set(PAHO_MQTT_CPP_LIB /usr/local/lib/libpaho-mqttpp3.so)

# Add include directories


# Set the source files for this directory
set(CODE_SOURCES
    main.cpp
    State_machine.cpp
)

# Include the parent directory to access headers
include_directories(${CMAKE_SOURCE_DIR}/include ${PAHO_MQTT_C_INCLUDE_DIR} ${PAHO_MQTT_CPP_INCLUDE_DIR})

link_directories(MqttSendRecv)
add_executable(main ${SOURCES} )
target_link_libraries(main soem 
	${PAHO_MQTT_C_LIB}
	${PAHO_MQTT_CPP_LIB}
)

# Pass the source files to the parent scope
set(SOURCES ${SOURCES} PARENT_SCOPE)
