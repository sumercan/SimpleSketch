#ifndef SIMPLE_SKETCH_RINGDRAWTOOL_H
#define SIMPLE_SKETCH_RINGDRAWTOOL_H

#include "IDrawTool.h"
#include <glm/glm.hpp>
#include "../../primitives/Ring.h"
#include "../../primitives/Point.h"

class RingDrawTool : public IDrawTool {
public:
    RingDrawTool();
    ~RingDrawTool() override;

    void onTouch(int action, double worldX, double worldY,
                 float thickness, double zoomLevel,
                 SnapManager& snapManager,
                 const std::vector<std::pair<double,double>>& snapGrips,
                 SnapManager::SnapResult& outSnapResult) override;

    void cancel() override;
    void drawPreview(GLuint shaderProgram, ShapeBox* box) override;
    void resetPreview() override;
    bool hasPendingCreate() const override { return pendingCreate; }
    int placedPoints() const override { return isDrawing ? 1 : 0; }
    glm::dvec2 lastPlaced() const override { return startWorldPos; }
    void restartStep() override { currentWorldPos = startWorldPos; }
    void movePlaced(double x, double y) override { startWorldPos = currentWorldPos = {x, y}; }

private:
    Basic_Ring* previewRing = nullptr;
    Basic_Point* previewCenter = nullptr;
    bool isDrawing = false;
    bool hasPreview = false;
    bool pendingCreate = false;

    glm::dvec2 startWorldPos{0.0, 0.0};
    glm::dvec2 currentWorldPos{0.0, 0.0};
    double pendingWorldX = 0.0, pendingWorldY = 0.0;
    float pendingThickness = 1.0f;
    float previewThickness = 1.0f;
};

#endif // SIMPLE_SKETCH_RINGDRAWTOOL_H
