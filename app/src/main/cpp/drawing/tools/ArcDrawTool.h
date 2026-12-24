#ifndef SIMPLE_SKETCH_ARCDRAWTOOL_H
#define SIMPLE_SKETCH_ARCDRAWTOOL_H

#include "IDrawTool.h"
#include <cmath>
#include <glm/glm.hpp>
#include "../../primitives/Arc.h"
#include "../../primitives/Line.h"
#include "../../primitives/Point.h"

class ArcDrawTool : public IDrawTool {
public:
    ArcDrawTool();
    ~ArcDrawTool() override;

    void onTouch(int action, double worldX, double worldY,
                 float thickness, double zoomLevel,
                 SnapManager& snapManager,
                 const std::vector<std::pair<double,double>>& snapGrips,
                 SnapManager::SnapResult& outSnapResult) override;

    void cancel() override;
    void drawPreview(GLuint shaderProgram, ShapeBox* box) override;
    void resetPreview() override;
    bool hasPendingCreate() const override { return pendingCreate; }
    bool continuesGesture() const override { return arcStep > 0; }
    int placedPoints() const override { return arcStep; }
    glm::dvec2 lastPlaced() const override { return arcStep == 2 ? glm::dvec2(arcStartX, arcStartY) : glm::dvec2(arcCenterX, arcCenterY); }
    // Süpürme başlangıçtan yeniden izlenir: parmak nereye inerse yay oraya KISA yoldan uzanır, kaydırınca 180°'yi de geçer.
    void restartStep() override {
        currentWorldPos = lastPlaced();
        sweptAngle = 0.0;
        lastAngle = std::atan2(arcStartY - arcCenterY, arcStartX - arcCenterX);
    }

private:
    Basic_Arc* previewArc = nullptr;
    Basic_Line* previewLine = nullptr;
    Basic_Point* previewCenter = nullptr;

    int arcStep = 0;
    double arcCenterX = 0.0, arcCenterY = 0.0;
    double arcStartX = 0.0, arcStartY = 0.0;
    // PARMAĞIN YÖNÜ (2026-11-29, kullanıcı kararı "parmağın yönünü izle"): başlangıçtan itibaren parmağın merkez etrafında
    // süpürdüğü İŞARETLİ açı (her karede ±π içine sarılan farkların toplamı). Negatifse yay saat yönünde çizilmiştir.
    double sweptAngle = 0.0, lastAngle = 0.0;
    bool pendingClockwise = false;
    void trackSweep(double x, double y);

    bool hasPreview = false;
    bool pendingCreate = false;

    glm::dvec2 currentWorldPos{0.0, 0.0};
    double pendingWorldX = 0.0, pendingWorldY = 0.0;
    // Oluşturulacak yayın merkezi / başlangıcı parmak kalkınca BURAYA kopyalanır (2026-11-18): oluşturma bir sonraki
    // karede; araya inen yeni dokunuş arcCenter / arcStart'ı (yeni yayın merkezi) değiştirir, bekleyen yay onları okursa
    // yanlış yerde oluşur.
    double pendingCenterX = 0.0, pendingCenterY = 0.0;
    double pendingStartX = 0.0, pendingStartY = 0.0;
    float pendingThickness = 1.0f;
    float previewThickness = 1.0f;
};

#endif // SIMPLE_SKETCH_ARCDRAWTOOL_H
