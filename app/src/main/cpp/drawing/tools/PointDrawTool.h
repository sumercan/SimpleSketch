#ifndef SIMPLE_SKETCH_POINTDRAWTOOL_H
#define SIMPLE_SKETCH_POINTDRAWTOOL_H

#include "IDrawTool.h"
#include <glm/glm.hpp>

class PointDrawTool : public IDrawTool {
public:
    PointDrawTool();
    ~PointDrawTool() override = default;

    void onTouch(int action, double worldX, double worldY,
                 float thickness, double zoomLevel,
                 SnapManager& snapManager,
                 const std::vector<std::pair<double,double>>& snapGrips,
                 SnapManager::SnapResult& outSnapResult) override;

    void cancel() override;
    void drawPreview(GLuint shaderProgram, ShapeBox* box) override;
    void resetPreview() override;
    bool hasPendingCreate() const override { return pendingCreate; }

private:
    // isDrawing: ACTION_UP'ın YALNIZCA kendi ACTION_DOWN'ıyla eşleşmesini sağlar.
    // cancel() bunu düşürdüğü için pinch-zoom sonrası gelen POINTER_UP/UP sahte
    // bir nokta oluşturamaz (bkz. DrawingManager::cancelDraw yorumu).
    bool isDrawing = false;
    bool pendingCreate = false;
    glm::dvec2 startWorldPos{0.0, 0.0};
    float pendingThickness = 1.0f;
};

#endif // SIMPLE_SKETCH_POINTDRAWTOOL_H
