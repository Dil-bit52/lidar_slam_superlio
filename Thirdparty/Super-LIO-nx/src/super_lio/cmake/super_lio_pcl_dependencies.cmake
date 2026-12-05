if(PCL_FOUND AND DEFINED PCL_VERSION AND NOT PCL_VERSION VERSION_EQUAL "1.12.1")
  message(FATAL_ERROR
    "super_lio requires PCL 1.12.1, but PCL ${PCL_VERSION} is already loaded")
endif()

set(_super_lio_vtk_setting_was_defined FALSE)
if(DEFINED CMAKE_DISABLE_FIND_PACKAGE_VTK)
  set(_super_lio_vtk_setting_was_defined TRUE)
  set(_super_lio_saved_vtk_setting "${CMAKE_DISABLE_FIND_PACKAGE_VTK}")
endif()

set(CMAKE_DISABLE_FIND_PACKAGE_VTK TRUE)
find_package(PCL 1.12.1 EXACT REQUIRED COMPONENTS
  common
  io
  filters
  kdtree
  registration
)

if(_super_lio_vtk_setting_was_defined)
  set(CMAKE_DISABLE_FIND_PACKAGE_VTK "${_super_lio_saved_vtk_setting}")
else()
  unset(CMAKE_DISABLE_FIND_PACKAGE_VTK)
endif()
unset(_super_lio_saved_vtk_setting)
unset(_super_lio_vtk_setting_was_defined)
