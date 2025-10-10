cmake_minimum_required(VERSION 3.10)
project(Hydrive)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(Hydrive_INCLUDE_INSTALL_DIR include/SteeringTB)


# Manually specify the paths if CMake cannot find them automatically
set(PAHO_MQTT_C_INCLUDE_DIR 	/usr/local/include)
set(PAHO_MQTT_C_LIB 		/usr/local/lib/libpaho-mqtt3as.so)
set(PAHO_MQTT_CPP_INCLUDE_DIR 	/usr/local/include)
set(PAHO_MQTT_CPP_LIB 		/usr/local/lib/libpaho-mqttpp3.so)


# Apply Xenomai CFLAGS
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra ")

# Collect sources
file(GLOB GUI_SOURCES 		include/GUIConnect/*.cpp)
file(GLOB MAIN_CODE 		code/*.cpp)
file(GLOB MAIN_INCLUDE_CODE 	code/include/*.cpp)

# Collect headers
file(GLOB GUI_HEADERS 		include/GUIConnect/*.h)
file(GLOB MAIN_HEADERS 		code/*.h)
file(GLOB MAIN_INCLUDE_HEADERS 	code/include/*.h)

#add_subdirectory(code)


add_executable(Hydrive ${SOURCES} ${GUI_SOURCES} ${TRY_SOURCES} ${MAIN_CODE} ${MAIN_INCLUDE_CODE})

target_link_libraries(Hydrive PRIVATE
    /opt/etherlab/lib/libethercat.so
    ${PAHO_MQTT_C_LIB}
    ${PAHO_MQTT_CPP_LIB}
    -lboost_thread
    -lpthread
    -lmodbus
)



# Set include directories
target_include_directories(Hydrive  PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include/GUIconnect>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/code>  
        $<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/code/include>  
	$<INSTALL_INTERFACE:include/Hydrive>
	${PAHO_MQTT_C_INCLUDE_DIR} ${PAHO_MQTT_CPP_INCLUDE_DIR})

message(STATUS "LIB_DIR: ${Hydrive_LIB_INSTALL_DIR}")

install(TARGETS Hydrive EXPORT SteeringTBConfig DESTINATION ${SteeringTB_LIB_INSTALL_DIR}) 

install(EXPORT HydriveConfig DESTINATION share/SteeringTB/cmake)

install(FILES
	${GUI_HEADERS}
	${MAIN_HEADERS}
	${MAIN_INCLUDE_HEADERS}
	${PAHO_MQTT_C_LIB} 
	${PAHO_MQTT_CPP_LIB}
	DESTINATION ${Hydrive_INCLUDE_INSTALL_DIR} )



