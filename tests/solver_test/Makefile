# Kısıtlama çözücüsü testleri — PARALEL ve ARTIMLI derleme (2026-11-14).
# Eskiden tek g++ çağrısı bütün kaynakları her seferinde SIRAYLA derliyordu (ASan'da dakikalar).
# Kullanım: build_and_run.sh / build_and_run_asan.sh bunu çağırır (make -j, BUILD=normal|asan).
# Yeni bir uygulama kaynağı eklenince SRCS listesine ekle.
CPP := ../../app/src/main/cpp
BUILD ?= normal
SRCS := \
    $(CPP)/ShapeBox.cpp \
    $(CPP)/utils/Geometry.cpp \
    $(CPP)/editing/IntersectionManager.cpp \
    $(CPP)/editing/TrimTool.cpp \
    $(CPP)/editing/ExtendTool.cpp \
    $(CPP)/editing/FilletTool.cpp \
    $(CPP)/editing/ChamferTool.cpp \
    $(CPP)/editing/CornerArtifacts.cpp \
    $(CPP)/editing/OffsetTool.cpp \
    $(CPP)/editing/MirrorTool.cpp \
    $(CPP)/editing/ArrayTool.cpp \
    $(CPP)/editing/RotateTool.cpp \
    $(CPP)/editing/ScaleTool.cpp \
    $(CPP)/constraints/ConstraintList.cpp \
    $(CPP)/rendering/ConstraintHitTester.cpp \
    $(CPP)/rendering/DimensionLabelLayout.cpp \
    $(CPP)/rendering/Text7SegmentRenderer.cpp \
    $(CPP)/constraints/types/CoincidentConstraint.cpp \
    $(CPP)/constraints/types/GeometricConstraints.cpp \
    $(CPP)/constraints/types/DimensionalConstraints.cpp \
    $(CPP)/constraints/types/AngleConstraint.cpp \
    $(CPP)/constraints/types/PointOnShapeConstraint.cpp \
    $(CPP)/constraints/solver/ConstraintSolver.cpp \
    $(CPP)/constraints/solver/ConstraintResiduals.cpp \
    $(CPP)/constraints/solver/DragSolver.cpp \
    $(CPP)/storage/ShapeRepository.cpp \
    $(CPP)/input/InputHandler.cpp \
    $(CPP)/storage/HistoryManager.cpp \
    $(CPP)/storage/JsonSerializer.cpp \
    $(CPP)/storage/SessionRecorder.cpp \
    $(CPP)/storage/DxfExporter.cpp \
    $(CPP)/primitives/Point.cpp \
    $(CPP)/primitives/Line.cpp \
    $(CPP)/primitives/Arc.cpp \
    $(CPP)/primitives/Ring.cpp \
    $(CPP)/primitives/Ellipse.cpp \
    $(CPP)/snap/SnapManager.cpp \
    $(CPP)/drawing/tools/PolylineDrawTool.cpp \
    $(CPP)/drawing/tools/PointDrawTool.cpp \
    $(CPP)/drawing/tools/LineDrawTool.cpp \
    $(CPP)/drawing/tools/ArcDrawTool.cpp \
    $(CPP)/drawing/tools/RingDrawTool.cpp \
    $(CPP)/drawing/tools/RectDrawTool.cpp \
    $(CPP)/drawing/tools/PolygonDrawTool.cpp \
    $(CPP)/drawing/tools/EllipseDrawTool.cpp \
    $(CPP)/drawing/DrawingManager.cpp \
    $(CPP)/rendering/ConstraintRenderer.cpp \
    $(CPP)/rendering/AxisAndGridRenderer.cpp \
    $(CPP)/core/GLES_Renderer.cpp \
    $(CPP)/core/ModeDispatcher.cpp \
    $(CPP)/core/AimTarget.cpp \
    $(CPP)/rendering/AimRenderer.cpp \
    main.cpp $(wildcard test_*.cpp) gl_stub.cpp
INC := -I. -I$(CPP) -I$(CPP)/primitives -I$(CPP)/utils -I$(CPP)/external -I$(CPP)/editing -I$(CPP)/storage \
       -I$(CPP)/constraints -I$(CPP)/constraints/types -I$(CPP)/constraints/solver -I$(CPP)/snap -I$(CPP)/rendering -I$(CPP)/input
ifeq ($(BUILD),asan)
  FLAGS := -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer
  BIN := test_solver_asan
else ifeq ($(BUILD),cov)
  # Kapsam ölçümü (tools/coverage.sh): -O0 ki satır/dal eşlemesi birebir olsun
  FLAGS := -O0 -g --coverage
  BIN := test_solver_cov
else ifeq ($(BUILD),prof)
  # Profil (gprof; perf_event_paranoid nedeniyle perf yok): -O2 + -pg, satır içi açma kapalı ki işlevler görünsün
  FLAGS := -O2 -g -pg -fno-inline-functions -fno-omit-frame-pointer
  BIN := test_solver_prof
else
  FLAGS := -O2
  BIN := test_solver
endif
# SS_DRAGSTATS: sürükleme çözücüsü sayaçları (Aşama B ölçümü, DragSolver::Stats) yalnız test ikilisinde derlenir;
# basım SS_DRAGSTATS=1 ortam değişkeniyle açılır (main.cpp). Uygulama derlemesinde tanımsız.
DEFS := -DSS_DRAGSTATS
OBJDIR := .obj/$(BUILD)
OBJS := $(patsubst %.cpp,$(OBJDIR)/%.o,$(subst $(CPP)/,app/,$(SRCS)))

$(BIN): $(OBJS)
	g++ $(FLAGS) $(OBJS) -o $@

$(OBJDIR)/app/%.o: $(CPP)/%.cpp
	@mkdir -p $(dir $@)
	g++ -std=c++17 $(FLAGS) $(DEFS) -Wall $(INC) -MMD -MP -c $< -o $@

$(OBJDIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	g++ -std=c++17 $(FLAGS) $(DEFS) -Wall $(INC) -MMD -MP -c $< -o $@

-include $(OBJS:.o=.d)
