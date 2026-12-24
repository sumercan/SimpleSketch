#ifndef SIMPLE_SKETCH_ELLIPSEDRAWTOOL_H
#define SIMPLE_SKETCH_ELLIPSEDRAWTOOL_H

#include "IDrawTool.h"
#include <glm/glm.hpp>
#include "../../primitives/Ellipse.h"

// RectDrawTool ile AYNI köşegen-sürükleme deseni — köşeden köşeye sürüklenen kutuya
// eksen-hizalı bir elips İÇ TEĞET olarak yerleştirilir (merkez = kutunun ortası,
// rx/ry = kutunun yarı-genişliği/yarı-yüksekliği).
class EllipseDrawTool : public IDrawTool {
public:
    EllipseDrawTool();
    ~EllipseDrawTool() override;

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

private:
    Basic_Ellipse* previewEllipse = nullptr;
    bool isDrawing = false;
    bool hasPreview = false;
    bool pendingCreate = false;

    glm::dvec2 startWorldPos{0.0, 0.0};
    glm::dvec2 currentWorldPos{0.0, 0.0};
    double pendingWorldX = 0.0, pendingWorldY = 0.0;
    float pendingThickness = 1.0f;
    float previewThickness = 1.0f;
};

#endif // SIMPLE_SKETCH_ELLIPSEDRAWTOOL_H
