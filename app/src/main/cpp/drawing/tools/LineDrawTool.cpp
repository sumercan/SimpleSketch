#include "LineDrawTool.h"
#include "../../utils/Utils.h"
#include <cmath>

LineDrawTool::LineDrawTool() = default;

LineDrawTool::~LineDrawTool() {
    delete previewLine;
}

void LineDrawTool::onTouch(int action, double worldX, double worldY,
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
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          true, startWorldPos.x, startWorldPos.y, zoomLevel);
        currentWorldPos = {outSnapResult.x, outSnapResult.y};
        previewThickness = thickness;
        hasPreview = true;
    } else if (action == ACTION_UP && isDrawing) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          true, startWorldPos.x, startWorldPos.y, zoomLevel);
        double dx = outSnapResult.x - startWorldPos.x;
        double dy = outSnapResult.y - startWorldPos.y;
        if (dx * dx + dy * dy < 1.0) {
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

void LineDrawTool::cancel() {
    isDrawing = false;
    hasPreview = false;
    pendingCreate = false;
}

void LineDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        box->create_line(startWorldPos.x, startWorldPos.y,
                         pendingWorldX, pendingWorldY,
                         pendingThickness, 0.7f, 0.7f, 0.7f);
        box->reloadGPU();
        box->pushState();
        pendingCreate = false;
    }

    if (!hasPreview) {
        if (previewLine != nullptr) {
            delete previewLine;
            previewLine = nullptr;
        }
        return;
    }

    if (previewLine == nullptr) {
        previewLine = new Basic_Line(startWorldPos.x, startWorldPos.y,
                                     currentWorldPos.x, currentWorldPos.y,
                                     previewThickness, 1.0f, 1.0f, 0.0f);
        previewLine->setupGPU();
    } else {
        previewLine->updateGeometry(startWorldPos.x, startWorldPos.y,
                                    currentWorldPos.x, currentWorldPos.y);
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    previewLine->draw(shaderProgram);
}

void LineDrawTool::resetPreview() {
    hasPreview = false;
    if (previewLine != nullptr) {
        delete previewLine;
        previewLine = nullptr;
    }
}
