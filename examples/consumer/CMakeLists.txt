cmake_minimum_required(VERSION 3.20)
project(AetherConsumer LANGUAGES CXX)
find_package(Aether CONFIG REQUIRED)
add_executable(my_simulation ../headless.cpp)
target_link_libraries(my_simulation PRIVATE Aether::aether)

enable_testing()
add_test(NAME installed_sdk_consumer COMMAND my_simulation)
