# For more information about using CMake with Android Studio, read the
# documentation: https://d.android.com/studio/projects/add-native-code.html.
# For more examples on how to use CMake, see https://github.com/android/ndk-samples.

# Sets the minimum CMake version required for this project.
cmake_minimum_required(VERSION 3.22.1)

# Declares the project name. The project name can be accessed via ${ PROJECT_NAME},
# Since this is the top level CMakeLists.txt, the project name is also accessible
# with ${CMAKE_PROJECT_NAME} (both CMake variables are in-sync within the top level
# build script scope).
project("native-lib")

# OpenGL ES 3 kütüphanesini ve Log kütüphanesini bul
find_library(GLES3_LIB GLESv3)
find_library(LOG_LIB log)

include_directories(
        ${CMAKE_CURRENT_SOURCE_DIR}/primitives
        ${CMAKE_CURRENT_SOURCE_DIR}/utils
        ${CMAKE_CURRENT_SOURCE_DIR}/external
        ${CMAKE_CURRENT_SOURCE_DIR}/input
        ${CMAKE_CURRENT_SOURCE_DIR}/drawing
        ${CMAKE_CURRENT_SOURCE_DIR}/drawing/tools
        ${CMAKE_CURRENT_SOURCE_DIR}/editing
        ${CMAKE_CURRENT_SOURCE_DIR}/constraints
        ${CMAKE_CURRENT_SOURCE_DIR}/constraints/types
        ${CMAKE_CURRENT_SOURCE_DIR}/constraints/solver
        ${CMAKE_CURRENT_SOURCE_DIR}/rendering
        ${CMAKE_CURRENT_SOURCE_DIR}/storage
        ${CMAKE_CURRENT_SOURCE_DIR}/core
        ${CMAKE_CURRENT_SOURCE_DIR}/snap
)

# Dosyaları ekle
add_library(${CMAKE_PROJECT_NAME} SHARED
        native-lib.cpp
        core/GLES_Renderer.cpp
        core/ModeDispatcher.cpp
        core/AimTarget.cpp
        rendering/AimRenderer.cpp
        ShapeBox.cpp
        input/InputHandler.cpp
        drawing/DrawingManager.cpp
        drawing/tools/PointDrawTool.cpp
        drawing/tools/LineDrawTool.cpp
        drawing/tools/ArcDrawTool.cpp
        drawing/tools/RingDrawTool.cpp
        drawing/tools/RectDrawTool.cpp
        drawing/tools/PolylineDrawTool.cpp
        drawing/tools/PolygonDrawTool.cpp
        drawing/tools/EllipseDrawTool.cpp
        editing/IntersectionManager.cpp
        editing/TrimTool.cpp
        editing/ExtendTool.cpp
        editing/FilletTool.cpp
        editing/ChamferTool.cpp
        editing/CornerArtifacts.cpp
        editing/OffsetTool.cpp
        editing/MirrorTool.cpp
        editing/ArrayTool.cpp
        editing/RotateTool.cpp
        editing/ScaleTool.cpp
        constraints/ConstraintList.cpp
        constraints/types/CoincidentConstraint.cpp
        constraints/types/GeometricConstraints.cpp
        constraints/types/DimensionalConstraints.cpp
        constraints/types/AngleConstraint.cpp
        constraints/types/PointOnShapeConstraint.cpp
        constraints/solver/ConstraintSolver.cpp
        constraints/solver/ConstraintResiduals.cpp
        constraints/solver/DragSolver.cpp
        rendering/Text7SegmentRenderer.cpp
        rendering/ConstraintRenderer.cpp
        rendering/ConstraintHitTester.cpp
        rendering/DimensionLabelLayout.cpp
        rendering/AxisAndGridRenderer.cpp
        storage/ShapeRepository.cpp
        storage/HistoryManager.cpp
        storage/JsonSerializer.cpp
        storage/SessionRecorder.cpp
        storage/DxfExporter.cpp
        snap/SnapManager.cpp
        primitives/Point.cpp
        primitives/Line.cpp
        primitives/Ring.cpp
        primitives/Arc.cpp
        primitives/Ellipse.cpp
        utils/Utils.cpp
        utils/Geometry.cpp)

# Kütüphaneleri birbirine bağla (linkle).
target_link_libraries(${CMAKE_PROJECT_NAME}
        # List libraries link to the target library
        ${GLES3_LIB}
        ${LOG_LIB}
        android
        log)
