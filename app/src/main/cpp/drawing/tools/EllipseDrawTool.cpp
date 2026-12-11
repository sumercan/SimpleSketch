#include "EllipseDrawTool.h"
#include "../../utils/Utils.h"
#include "../../ShapeBox.h"
#include <cmath>
#include <algorithm>

EllipseDrawTool::EllipseDrawTool() = default;

EllipseDrawTool::~EllipseDrawTool() {
    delete previewEllipse;
}

void EllipseDrawTool::onTouch(int action, double worldX, double worldY,
                              float thickness, double zoomLevel,
                              SnapManager& snapManager,
                              const std::vector<std::pair<double,double>>& snapGrips,
                              SnapManager::SnapResult& outSnapResult) {
    if (action == ACTION_DOWN) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          false, 0.0, 0.0, zoomLevel);
        startWorldPos = {outSnapResult.x, outSnapResult.y};
        currentWorldPos = startWorldPos;
        isDrawing = true;
        hasPreview = true;
        pendingCreate = false;
    } else if (action == ACTION_MOVE && isDrawing) {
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
        isDrawing = false;
        hasPreview = false;
        outSnapResult.type = SnapManager::SNAP_NONE;
        if (dx * dx + dy * dy < 1.0) {
            return; // çok küçük sürükleme = iptal (diğer çizim araçlarıyla aynı eşik)
        }
        pendingWorldX = outSnapResult.x;
        pendingWorldY = outSnapResult.y;
        pendingThickness = thickness;
        pendingCreate = true;
    }
}

void EllipseDrawTool::cancel() {
    isDrawing = false;
    hasPreview = false;
    pendingCreate = false;
}

void EllipseDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        double cx = (startWorldPos.x + pendingWorldX) * 0.5;
        double cy = (startWorldPos.y + pendingWorldY) * 0.5;
        double rx = std::max(std::fabs(pendingWorldX - startWorldPos.x) * 0.5, 1.0);
        double ry = std::max(std::fabs(pendingWorldY - startWorldPos.y) * 0.5, 1.0);
        box->create_ellipse(cx, cy, rx, ry, pendingThickness, 64, 0.7f, 0.7f, 0.7f);
        box->reloadGPU();
        box->pushState();
        pendingCreate = false;
    }

    if (!hasPreview) {
        if (previewEllipse != nullptr) {
            delete previewEllipse;
            previewEllipse = nullptr;
        }
        return;
    }

    double cx = (startWorldPos.x + currentWorldPos.x) * 0.5;
    double cy = (startWorldPos.y + currentWorldPos.y) * 0.5;
    double rx = std::max(std::fabs(currentWorldPos.x - startWorldPos.x) * 0.5, 0.1);
    double ry = std::max(std::fabs(currentWorldPos.y - startWorldPos.y) * 0.5, 0.1);

    if (previewEllipse == nullptr) {
        previewEllipse = new Basic_Ellipse(cx, cy, rx, ry, previewThickness, 64, 1.0f, 1.0f, 0.0f);
        previewEllipse->setupGPU();
    } else {
        previewEllipse->updateGeometry(cx, cy, rx, ry);
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    previewEllipse->draw(shaderProgram);
}

void EllipseDrawTool::resetPreview() {
    hasPreview = false;
    if (previewEllipse != nullptr) {
        delete previewEllipse;
        previewEllipse = nullptr;
    }
}
