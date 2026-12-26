#include "ArcDrawTool.h"
#include "../../utils/Utils.h"
#include <cmath>

static constexpr double kMinRadius = 0.01;   // mm

ArcDrawTool::ArcDrawTool() = default;

void ArcDrawTool::trackSweep(double x, double y) {
    const double dx = x - arcCenterX, dy = y - arcCenterY;
    if (dx * dx + dy * dy < 1e-24) return;   // merkezin üstü: yön tanımsız
    const double a = std::atan2(dy, dx);
    double d = a - lastAngle;
    while (d > M_PI) d -= 2.0 * M_PI;
    while (d <= -M_PI) d += 2.0 * M_PI;
    sweptAngle += d;
    lastAngle = a;
}

ArcDrawTool::~ArcDrawTool() {
    delete previewArc;
    delete previewLine;
    delete previewCenter;
}

void ArcDrawTool::onTouch(int action, double worldX, double worldY,
                          float thickness, double zoomLevel,
                          SnapManager& snapManager,
                          const std::vector<std::pair<double,double>>& snapGrips,
                          SnapManager::SnapResult& outSnapResult) {
    if (action == ACTION_DOWN) {
        if (arcStep == 0) {
            // 1. tıklama: merkezi kaydet (point snap, açı snap yok)
            outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                              false, 0.0, 0.0, zoomLevel);
            arcCenterX = outSnapResult.x;
            arcCenterY = outSnapResult.y;
            arcStep = 1;
            hasPreview = true;
            currentWorldPos = {arcCenterX, arcCenterY};
        } else if (arcStep == 1) {
            // 2. tıklama: başlangıç noktasını kaydet (açı snap merkeze göre)
            outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                              true, arcCenterX, arcCenterY, zoomLevel);
            arcStartX = outSnapResult.x;
            arcStartY = outSnapResult.y;
            sweptAngle = 0.0;
            lastAngle = std::atan2(arcStartY - arcCenterY, arcStartX - arcCenterX);
            arcStep = 2;
            hasPreview = true;
            currentWorldPos = {arcStartX, arcStartY};
        }
    } else if (action == ACTION_MOVE) {
        if (arcStep > 0) {
            outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                              true, arcCenterX, arcCenterY, zoomLevel);
            currentWorldPos = {outSnapResult.x, outSnapResult.y};
            if (arcStep == 2) trackSweep(outSnapResult.x, outSnapResult.y);
            previewThickness = thickness;
            hasPreview = true;
        }
    } else if (action == ACTION_UP) {
        if (arcStep == 2) {
            outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                              true, arcCenterX, arcCenterY, zoomLevel);
            trackSweep(outSnapResult.x, outSnapResult.y);
            pendingClockwise = sweptAngle < 0.0;
            pendingCreate = true;
            pendingCenterX = arcCenterX; pendingCenterY = arcCenterY;
            pendingStartX = arcStartX;   pendingStartY = arcStartY;
            pendingWorldX = outSnapResult.x;
            pendingWorldY = outSnapResult.y;
            pendingThickness = thickness;
            arcStep = 0;
            hasPreview = false;
            outSnapResult.type = SnapManager::SNAP_NONE;
        }
    }
}

void ArcDrawTool::cancel() {
    arcStep = 0;
    hasPreview = false;
    pendingCreate = false;
}

void ArcDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        double adx = pendingWorldX - pendingStartX;
        double ady = pendingWorldY - pendingStartY;
        // Snap başlangıcı merkezin üstüne çekebiliyor: kiriş uzun olsa da yarıçap 0 olurdu (metamorfik tohum 313, 2026-12-24).
        const double startR = std::hypot(pendingStartX - pendingCenterX, pendingStartY - pendingCenterY);
        if (adx * adx + ady * ady >= 1.0 && startR >= kMinRadius) {
            if (!pendingClockwise) {
                box->create_arc(pendingCenterX, pendingCenterY,
                                pendingStartX, pendingStartY,
                                pendingWorldX, pendingWorldY,
                                pendingThickness, 0.7f, 0.7f, 0.7f);
            } else {
                // Saat yönünde çizildi: aynı yay, bitişten başlangıca CCW. Yarıçap ilk verilen noktadan alındığı için bitiş
                // önce BAŞLANGICIN çemberine izdüşürülür (parmağın kalktığı uzaklık yarıçapı belirlemez — CCW yoldaki gibi).
                const double r = std::hypot(pendingStartX - pendingCenterX, pendingStartY - pendingCenterY);
                const double ea = std::atan2(pendingWorldY - pendingCenterY, pendingWorldX - pendingCenterX);
                box->create_arc(pendingCenterX, pendingCenterY,
                                pendingCenterX + r * std::cos(ea), pendingCenterY + r * std::sin(ea),
                                pendingStartX, pendingStartY,
                                pendingThickness, 0.7f, 0.7f, 0.7f);
            }
            box->reloadGPU();
            box->pushState();
        }
        pendingCreate = false;
    }

    if (!hasPreview) {
        if (previewLine   != nullptr) { delete previewLine;   previewLine   = nullptr; }
        if (previewArc    != nullptr) { delete previewArc;    previewArc    = nullptr; }
        if (previewCenter != nullptr) { delete previewCenter; previewCenter = nullptr; }
        return;
    }

    if (arcStep > 0) {
        if (previewCenter == nullptr) {
            previewCenter = new Basic_Point(arcCenterX, arcCenterY, 1.0f, 1.0f, 0.0f, previewThickness);
            previewCenter->setupGPU();
        } else {
            previewCenter->updatePosition(arcCenterX, arcCenterY);
        }
        glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 1);
        previewCenter->draw(shaderProgram);
    }

    if (arcStep == 1) {
        if (previewArc != nullptr) { delete previewArc; previewArc = nullptr; }
        if (previewLine == nullptr) {
            previewLine = new Basic_Line(arcCenterX, arcCenterY,
                                         currentWorldPos.x, currentWorldPos.y,
                                         previewThickness, 1.0f, 1.0f, 0.0f);
            previewLine->setupGPU();
        } else {
            previewLine->updateGeometry(arcCenterX, arcCenterY,
                                        currentWorldPos.x, currentWorldPos.y);
        }
        glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
        previewLine->draw(shaderProgram);
    } else if (arcStep == 2) {
        if (previewLine != nullptr) { delete previewLine; previewLine = nullptr; }
        double dx = arcStartX - arcCenterX;
        double dy = arcStartY - arcCenterY;
        double radius = std::sqrt(dx * dx + dy * dy);
        double startAngle = std::atan2(dy, dx);
        double edx = currentWorldPos.x - arcCenterX;
        double edy = currentWorldPos.y - arcCenterY;
        double endAngle = std::atan2(edy, edx);
        double sweepAngle = endAngle - startAngle;
        while (sweepAngle <= 0) sweepAngle += 2.0 * M_PI;
        while (sweepAngle > 2.0 * M_PI) sweepAngle -= 2.0 * M_PI;
        if (sweptAngle < 0.0) {   // saat yönünde: önizleme de bitişten başlangıca (oluşacak yayın aynısı)
            sweepAngle = 2.0 * M_PI - sweepAngle;
            startAngle = endAngle;
        }

        if (previewArc == nullptr) {
            previewArc = new Basic_Arc(arcCenterX, arcCenterY,
                                       arcStartX, arcStartY,
                                       currentWorldPos.x, currentWorldPos.y,
                                       previewThickness, 1.0f, 1.0f, 0.0f);
            previewArc->setupGPU();
            previewArc->updateGeometry(arcCenterX, arcCenterY, radius, startAngle, sweepAngle);   // yön (saat yönü) ilk karede de
        } else {
            previewArc->updateGeometry(arcCenterX, arcCenterY, radius, startAngle, sweepAngle);
        }
        glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
        previewArc->draw(shaderProgram);
    }
}

void ArcDrawTool::resetPreview() {
    arcStep = 0;
    hasPreview = false;
    if (previewLine   != nullptr) { delete previewLine;   previewLine   = nullptr; }
    if (previewArc    != nullptr) { delete previewArc;    previewArc    = nullptr; }
    if (previewCenter != nullptr) { delete previewCenter; previewCenter = nullptr; }
}
