#include "RingDrawTool.h"
#include "../../utils/Utils.h"
#include <cmath>

RingDrawTool::RingDrawTool() = default;

RingDrawTool::~RingDrawTool() {
    delete previewRing;
    delete previewCenter;
}

void RingDrawTool::onTouch(int action, double worldX, double worldY,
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
        // Ring yarıçapı için açı snap anlamsız; sadece point snap
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          false, 0.0, 0.0, zoomLevel);
        currentWorldPos = {outSnapResult.x, outSnapResult.y};
        previewThickness = thickness;
        hasPreview = true;
    } else if (action == ACTION_UP && isDrawing) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          false, 0.0, 0.0, zoomLevel);
        pendingCreate = true;
        pendingWorldX = outSnapResult.x;
        pendingWorldY = outSnapResult.y;
        pendingThickness = thickness;
        isDrawing = false;
        hasPreview = false;
        outSnapResult.type = SnapManager::SNAP_NONE;
    }
}

void RingDrawTool::cancel() {
    isDrawing = false;
    hasPreview = false;
    pendingCreate = false;
}

void RingDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        double dx = pendingWorldX - startWorldPos.x;
        double dy = pendingWorldY - startWorldPos.y;
        double radius = std::sqrt(dx * dx + dy * dy);
        if (radius >= 1.0) {
            box->create_ring(startWorldPos.x, startWorldPos.y, radius,
                             pendingThickness, 64, 0.7f, 0.7f, 0.7f);
            box->reloadGPU();
            box->pushState();
        }
        pendingCreate = false;
    }

    if (!hasPreview) {
        if (previewRing != nullptr) {
            delete previewRing;
            previewRing = nullptr;
        }
        if (previewCenter != nullptr) {
            delete previewCenter;
            previewCenter = nullptr;
        }
        return;
    }

    if (previewCenter == nullptr) {
        previewCenter = new Basic_Point(startWorldPos.x, startWorldPos.y,
                                        1.0f, 1.0f, 0.0f, previewThickness);
        previewCenter->setupGPU();
    } else {
        previewCenter->updatePosition(startWorldPos.x, startWorldPos.y);
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 1);
    previewCenter->draw(shaderProgram);

    double dx = currentWorldPos.x - startWorldPos.x;
    double dy = currentWorldPos.y - startWorldPos.y;
    double radius = std::sqrt(dx * dx + dy * dy);

    if (previewRing == nullptr) {
        previewRing = new Basic_Ring(startWorldPos.x, startWorldPos.y,
                                     radius, previewThickness, 64,
                                     1.0f, 1.0f, 0.0f);
        previewRing->setupGPU();
    } else {
        previewRing->updateGeometry(startWorldPos.x, startWorldPos.y, radius);
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    previewRing->draw(shaderProgram);
}

void RingDrawTool::resetPreview() {
    hasPreview = false;
    if (previewRing != nullptr) {
        delete previewRing;
        previewRing = nullptr;
    }
    if (previewCenter != nullptr) {
        delete previewCenter;
        previewCenter = nullptr;
    }
}
