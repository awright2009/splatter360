# Full COLMAP reconstruction linked into the desktop executable.
target_sources(splatter360 PRIVATE src/embedded_colmap.cpp src/embedded_rig.cpp)
target_compile_definitions(splatter360 PRIVATE S360_EMBED_COLMAP=1)
if(MSVC AND S360_COLMAP_PREFIX)
  # conda-forge colmap 4.2.1 CUDA, release ABI. The exported CMake targets
  # require upstream GUI and development packages even for headless consumers.
  set_property(TARGET splatter360 PROPERTY MSVC_RUNTIME_LIBRARY MultiThreadedDLL)
  set(lib "${S360_COLMAP_PREFIX}/Library/lib")
  if(NOT EXISTS "${lib}/colmap_exe.lib")
    message(FATAL_ERROR "S360_COLMAP_PREFIX must name the pinned Windows environment")
  endif()
  set_source_files_properties(src/embedded_rig.cpp PROPERTIES
    INCLUDE_DIRECTORIES "${S360_COLMAP_PREFIX}/Library/include;${S360_COLMAP_PREFIX}/Library/include/eigen3"
    COMPILE_DEFINITIONS "GLOG_USE_GLOG_EXPORT;GLOG_NO_ABBREVIATED_SEVERITIES;GLOG_VERSION_MAJOR=0;GLOG_VERSION_MINOR=7;COLMAP_HASH_STD")
  if(S360_MSVC_RUNTIME_LIB)
    target_link_libraries(splatter360 PRIVATE "${S360_MSVC_RUNTIME_LIB}")
  endif()
  file(GLOB colmap_libs "${lib}/colmap_*.lib")
  list(FILTER colmap_libs EXCLUDE REGEX "colmap_ui.lib$")
  target_link_libraries(splatter360 PRIVATE ${colmap_libs})
  foreach(dep IN ITEMS ceres ceres_cuda_kernels PoseLib glog gflags boost_program_options
       boost_graph boost_filesystem OpenImageIO OpenImageIO_Util faiss sqlite3 metis
       lz4 flann_cpp glew32 FreeImage libcurl libssl libcrypto onnxruntime_conda
       Qt6Core Qt6Widgets Qt6Gui Qt6OpenGL Qt6OpenGLWidgets)
    target_link_libraries(splatter360 PRIVATE "${lib}/${dep}.lib")
  endforeach()
  find_package(CUDAToolkit REQUIRED)
  target_link_libraries(splatter360 PRIVATE CUDA::curand CUDA::cublas CUDA::cusolver CUDA::cusparse
    CUDA::cudart_static opengl32 ws2_32 bcrypt shlwapi)
else()
  find_package(colmap 4.2.1 EXACT CONFIG REQUIRED)
  target_link_libraries(splatter360 PRIVATE colmap::colmap_exe)
endif()
foreach(stage IN ITEMS feature_extractor rig_configurator matches_importer mapper global_mapper model_converter)
  add_test(NAME embedded_${stage} COMMAND splatter360 --s360-sfm ${stage} --help)
endforeach()
install(FILES third_party/colmap/COPYING.txt DESTINATION licenses RENAME COLMAP.txt)
install(FILES third_party/colmap/VLFeat/LICENSE DESTINATION licenses RENAME VLFeat.txt)


