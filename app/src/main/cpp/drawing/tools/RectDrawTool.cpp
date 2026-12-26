#include "RectDrawTool.h"
#include "../../utils/Utils.h"
#include <cmath>
#include <algorithm>

static constexpr double kMinSide = 0.01;   // mm

RectDrawTool::RectDrawTool() = default;

RectDrawTool::~RectDrawTool() {
    deletePreview();
}

void RectDrawTool::deletePreview() {
    for (auto& e : previewEdges) {
        delete e;
        e = nullptr;
    }
}

void RectDrawTool::onTouch(int action, double worldX, double worldY,
                           float thickness, double zoomLevel,
                           SnapManager& snapManager,
                           const std::vector<std::pair<double,double>>& snapGrips,
                           SnapManager::SnapResult& outSnapResult) {
    if (action == ACTION_DOWN) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          false, 0.0, 0.0, zoomLevel);
        startWorldPos = {outSnapResult.x, outSnapResult.y};
        currentWorldPos = {outSnapResult.x, outSnapResult.y};
        isDrawing = true;
        hasPreview = true;
        pendingCreate = false;
    } else if (action == ACTION_MOVE && isDrawing) {
        // Açı snap köşegen için anlamsız (Ring'deki yarıçap gerekçesiyle aynı); sadece point snap
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          false, 0.0, 0.0, zoomLevel);
        currentWorldPos = {outSnapResult.x, outSnapResult.y};
        previewThickness = thickness;
        hasPreview = true;
    } else if (action == ACTION_UP && isDrawing) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          false, 0.0, 0.0, zoomLevel);
        double dx = outSnapResult.x - startWorldPos.x;
        double dy = outSnapResult.y - startWorldPos.y;
        // Köşegen uzun olsa da TEK kenar sıfıra inebilir: Snap iki köşeyi aynı eksene çekince sıfır genişlikte dikdörtgen
        // (iki sıfır boylu çizgi) kalıyor, sonraki ölçüler boş yere reddediliyordu (metamorfik tohum 235, 2026-12-24).
        if (dx * dx + dy * dy < 1.0 || std::fabs(dx) < kMinSide || std::fabs(dy) < kMinSide) {
            isDrawing = false;
            hasPreview = false;
            outSnapResult.type = SnapManager::SNAP_NONE;
            return;
        }
        pendingWorldX = outSnapResult.x;
        pendingWorldY = outSnapResult.y;
        pendingCreate = true;
        pendingThickness = thickness;
        isDrawing = false;
        hasPreview = false;
        outSnapResult.type = SnapManager::SNAP_NONE;
    }
}

void RectDrawTool::cancel() {
    isDrawing = false;
    hasPreview = false;
    pendingCreate = false;
}

void RectDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        box->create_rect(startWorldPos.x, startWorldPos.y,
                         pendingWorldX, pendingWorldY,
                         pendingThickness, 0.7f, 0.7f, 0.7f);
        box->reloadGPU();
        box->pushState();
        pendingCreate = false;
    }

    if (!hasPreview) {
        deletePreview();
        return;
    }

    double left = std::min(startWorldPos.x, currentWorldPos.x);
    double right = std::max(startWorldPos.x, currentWorldPos.x);
    double bottom = std::min(startWorldPos.y, currentWorldPos.y);
    double top = std::max(startWorldPos.y, currentWorldPos.y);

    // 0=üst, 1=sağ, 2=alt, 3=sol — create_rect'teki kenar sırasıyla aynı
    double ex1[4] = {left, right, right, left};
    double ey1[4] = {top, top, bottom, bottom};
    double ex2[4] = {right, right, left, left};
    double ey2[4] = {top, bottom, bottom, top};

    for (int i = 0; i < 4; i++) {
        if (previewEdges[i] == nullptr) {
            previewEdges[i] = new Basic_Line(ex1[i], ey1[i], ex2[i], ey2[i],
                                             previewThickness, 1.0f, 1.0f, 0.0f);
            previewEdges[i]->setupGPU();
        } else {
            previewEdges[i]->updateGeometry(ex1[i], ey1[i], ex2[i], ey2[i]);
        }
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    for (auto* e : previewEdges) e->draw(shaderProgram);
}

void RectDrawTool::resetPreview() {
    hasPreview = false;
    deletePreview();
}
