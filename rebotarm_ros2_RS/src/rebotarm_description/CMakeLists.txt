cmake_minimum_required(VERSION 3.16)
project(rebotarm_description NONE)
find_package(ament_cmake REQUIRED)

# SDK and standalone viewers use relative paths. Only ROS needs package URIs.
get_filename_component(rs "${CMAKE_CURRENT_SOURCE_DIR}/../../../Rebot_Arm_description/RS" ABSOLUTE)
set(urdf "${rs}/urdf/ReBot_Arm_RS.urdf")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${urdf}")
file(READ "${urdf}" xml)
string(REPLACE "../meshes/" "package://${PROJECT_NAME}/RS/meshes/" xml "${xml}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ReBot_Arm_RS.urdf" "${xml}")

set(dest "share/${PROJECT_NAME}/RS")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/ReBot_Arm_RS.urdf" DESTINATION "${dest}/urdf")
install(DIRECTORY "${rs}/meshes" "${rs}/mjcf" "${rs}/config" "${rs}/licenses" DESTINATION "${dest}")
install(DIRECTORY "${rs}/cameras/meshes" "${rs}/cameras/urdf" "${rs}/cameras/textures"
        DESTINATION "${dest}/cameras")
install(FILES "${rs}/THIRD_PARTY_MODELS.md" DESTINATION "${dest}")
install(FILES "${rs}/cameras/source.json" DESTINATION "${dest}/cameras")
ament_package()
