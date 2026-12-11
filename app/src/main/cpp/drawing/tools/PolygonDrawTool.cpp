#include "PolygonDrawTool.h"
#include "../../utils/Utils.h"
#include "../../ShapeBox.h"
#include <cmath>

PolygonDrawTool::PolygonDrawTool() = default;

PolygonDrawTool::~PolygonDrawTool() {
    deletePreviewEdges();
    delete previewCenter;
    delete previewCircle;
}

void PolygonDrawTool::setSides(int s) {
    // Üst sınır: her kenar ayrı bir Line + kısıtlamalar; çözücünün maliyeti kenar
    // sayısıyla kübik büyür. 500 kenar emülatörde ~25 sn donma yaptı; 64 kenarda
    // sürükleme masaüstünde ~21 ms (bkz. MainActivity.MAX_POLYGON_SIDES, aynı değer).
    if (s >= 3 && s <= kMaxSides) sides = s;
}

void PolygonDrawTool::deletePreviewEdges() {
    for (auto* e : previewEdges) delete e;
    previewEdges.clear();
}

void PolygonDrawTool::onTouch(int action, double worldX, double worldY,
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
        // Ring'deki gerekçeyle aynı: yarıçap için açı snap anlamsız, sadece point snap.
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
            return; // çok küçük sürükleme = iptal (Line/Ring/Rect ile aynı eşik)
        }
        pendingWorldX = outSnapResult.x;
        pendingWorldY = outSnapResult.y;
        pendingThickness = thickness;
        pendingCreate = true;
    }
}

void PolygonDrawTool::cancel() {
    isDrawing = false;
    hasPreview = false;
    pendingCreate = false;
}

void PolygonDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        double dx = pendingWorldX - startWorldPos.x;
        double dy = pendingWorldY - startWorldPos.y;
        double radius = std::sqrt(dx * dx + dy * dy);
        if (box->create_polygon(startWorldPos.x, startWorldPos.y, radius, sides,
                                pendingThickness, 0.7f, 0.7f, 0.7f)) {
            box->reloadGPU();
            box->pushState();
        }
        pendingCreate = false;
    }

    if (!hasPreview) {
        deletePreviewEdges();
        if (previewCenter != nullptr) {
            delete previewCenter;
            previewCenter = nullptr;
        }
        if (previewCircle != nullptr) {
            delete previewCircle;
            previewCircle = nullptr;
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

    // commit'te eklenen yardımcı çevrel dairenin önizlemesi (WYSIWYG) — diğer tüm
    // önizleme elemanları gibi sarı (Ring/RectDrawTool ile aynı önizleme rengi
    // konvansiyonu; nihai rengin mavi/yardımcı olması sadece commit sonrası geçerli).
    if (previewCircle == nullptr) {
        previewCircle = new Basic_Ring(startWorldPos.x, startWorldPos.y, radius,
                                       previewThickness, 64, 1.0f, 1.0f, 0.0f);
        previewCircle->setupGPU();
    } else {
        previewCircle->updateGeometry(startWorldPos.x, startWorldPos.y, radius);
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    previewCircle->draw(shaderProgram);

    // `sides` araç değişmeden ortasında değişebileceğinden (dialog her dokunuşta
    // yeniden açılıyor) önizlemeyi her karede sıfırdan kurmak en basit/güvenli yol.
    if ((int)previewEdges.size() != sides) {
        deletePreviewEdges();
        previewEdges.resize(sides, nullptr);
    }
    for (int i = 0; i < sides; i++) {
        int j = (i + 1) % sides;
        double angle1 = (double)i * 2.0 * M_PI / (double)sides;
        double angle2 = (double)j * 2.0 * M_PI / (double)sides;
        double x1 = startWorldPos.x + radius * std::cos(angle1);
        double y1 = startWorldPos.y + radius * std::sin(angle1);
        double x2 = startWorldPos.x + radius * std::cos(angle2);
        double y2 = startWorldPos.y + radius * std::sin(angle2);
        if (previewEdges[i] == nullptr) {
            previewEdges[i] = new Basic_Line(x1, y1, x2, y2, previewThickness, 1.0f, 1.0f, 0.0f);
            previewEdges[i]->setupGPU();
        } else {
            previewEdges[i]->updateGeometry(x1, y1, x2, y2);
        }
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    for (auto* e : previewEdges) e->draw(shaderProgram);
}

void PolygonDrawTool::resetPreview() {
    hasPreview = false;
    deletePreviewEdges();
    if (previewCenter != nullptr) {
        delete previewCenter;
        previewCenter = nullptr;
    }
    if (previewCircle != nullptr) {
        delete previewCircle;
        previewCircle = nullptr;
    }
}
