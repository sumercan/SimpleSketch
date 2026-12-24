#ifndef SIMPLE_SKETCH_POLYGONDRAWTOOL_H
#define SIMPLE_SKETCH_POLYGONDRAWTOOL_H

#include "IDrawTool.h"
#include <glm/glm.hpp>
#include <vector>
#include "../../primitives/Line.h"
#include "../../primitives/Point.h"
#include "../../primitives/Ring.h"

// Çokgen: RingDrawTool ile AYNI merkez+yarıçap sürükleme deseni (DOWN=merkez,
// MOVE=canlı yarıçap önizleme, UP=commit), ama kenar SAYISI Kotlin tarafından
// önceden (butona dokununca açılan dialog ile) setSides() ile ayarlanıyor —
// dialog dokunma/sürükleme BAŞLAMADAN ÖNCE gösteriliyor (Array/Rotate/Scale'in
// "önce çiz, sonra değer sor" akışının TERSİ, CONTEXT.md "Çokgen" notuna bkz).
class PolygonDrawTool : public IDrawTool {
public:
    PolygonDrawTool();
    ~PolygonDrawTool() override;

    static constexpr int kMaxSides = 64;
    void setSides(int sides);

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
    int sides = 3; // varsayılan üçgen

    std::vector<Basic_Line*> previewEdges;
    Basic_Point* previewCenter = nullptr;
    Basic_Ring* previewCircle = nullptr; // commit'te eklenen yardımcı çevrel dairenin önizlemesi
    bool isDrawing = false;
    bool hasPreview = false;
    bool pendingCreate = false;

    glm::dvec2 startWorldPos{0.0, 0.0};
    glm::dvec2 currentWorldPos{0.0, 0.0};
    double pendingWorldX = 0.0, pendingWorldY = 0.0;
    float pendingThickness = 1.0f;
    float previewThickness = 1.0f;

    void deletePreviewEdges();
};

#endif // SIMPLE_SKETCH_POLYGONDRAWTOOL_H
