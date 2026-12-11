#include "PointDrawTool.h"
#include "../../utils/Utils.h"

PointDrawTool::PointDrawTool() = default;

void PointDrawTool::onTouch(int action, double worldX, double worldY,
                            float thickness, double zoomLevel,
                            SnapManager& snapManager,
                            const std::vector<std::pair<double,double>>& snapGrips,
                            SnapManager::SnapResult& outSnapResult) {
    if (action == ACTION_DOWN) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          false, 0.0, 0.0, zoomLevel);
        startWorldPos = {outSnapResult.x, outSnapResult.y};
        pendingThickness = thickness;
        isDrawing = true;
        pendingCreate = false;
    } else if (action == ACTION_UP && isDrawing) {
        pendingCreate = true;
        pendingThickness = thickness;
        isDrawing = false;
        outSnapResult.type = SnapManager::SNAP_NONE;
    }
}

void PointDrawTool::cancel() {
    isDrawing = false;
    pendingCreate = false;
}

void PointDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        box->create_point(startWorldPos.x, startWorldPos.y,
                          0.7f, 0.7f, 0.7f, pendingThickness);
        box->reloadGPU();
        box->pushState();
        pendingCreate = false;
    }
}

void PointDrawTool::resetPreview() {
    pendingCreate = false;
}
