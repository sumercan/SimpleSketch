#include "PolylineDrawTool.h"
#include "../../utils/Utils.h"
#include <cmath>

PolylineDrawTool::PolylineDrawTool() = default;

PolylineDrawTool::~PolylineDrawTool() {
    delete previewLine;
}

void PolylineDrawTool::onTouch(int action, double worldX, double worldY,
                               float thickness, double zoomLevel,
                               SnapManager& snapManager,
                               const std::vector<std::pair<double,double>>& snapGrips,
                               SnapManager::SnapResult& outSnapResult) {
    if (action == ACTION_DOWN) {
        downWorldPos = {worldX, worldY};
        if (!isActive) {
            // Zincirin ilk noktası — dokunulan yer başlangıç olur.
            outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                              false, 0.0, 0.0, zoomLevel);
            chainStart = {outSnapResult.x, outSnapResult.y};
        } else {
            // Zincir zaten sürüyor: yeni segmentin başlangıcı ÖNCEKİ ucun konumu
            // (chainStart), dokunulan yerin kendisi önemli değil — MOVE ile güncellenir.
            outSnapResult.type = SnapManager::SNAP_NONE;
        }
        currentWorldPos = chainStart;
        isDrawing = true;
        hasPreview = true;
        pendingCreate = false;
    } else if (action == ACTION_MOVE && isDrawing) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          true, chainStart.x, chainStart.y, zoomLevel);
        currentWorldPos = {outSnapResult.x, outSnapResult.y};
        previewThickness = thickness;
        hasPreview = true;
    } else if (action == ACTION_UP && isDrawing) {
        outSnapResult = snapManager.apply(worldX, worldY, snapGrips,
                                          true, chainStart.x, chainStart.y, zoomLevel);
        double dx = outSnapResult.x - chainStart.x;
        double dy = outSnapResult.y - chainStart.y;
        // Dokunma: parmak bastığı yerden neredeyse hiç kımıldamadı. Zincir sürerken
        // DOWN herhangi bir yerde olabilir, bu yüzden segment boyuna (chainStart'a
        // uzaklık) bakmak yetmez — öyle ölçülünce uzaktaki bir dokunuş zinciri
        // bitirmek yerine oraya bir segment ekliyordu (emülatörde görüldü).
        double mx = worldX - downWorldPos.x;
        double my = worldY - downWorldPos.y;
        double tapRadius = kTapRadius / (zoomLevel > 1e-6 ? zoomLevel : 1e-6);
        bool isTap = endsChain >= 0 ? endsChain != 0 : mx * mx + my * my < tapRadius * tapRadius;
        isDrawing = false;
        hasPreview = false;
        outSnapResult.type = SnapManager::SNAP_NONE;
        if (isTap || dx * dx + dy * dy < 1.0) {
            // Dokunma ya da sıfır boylu segment = zinciri bitir (henüz hiç segment
            // yoksa Line'daki gibi sessizce iptal olur, fark etmez).
            isActive = false;
            lastLine = nullptr;
            firstLine = nullptr;
            segmentCount = 0;
            return;
        }
        // Zincirin başlangıcına dönüldü mü? (ilk segmentin START'ı; en az iki segment
        // zaten varsa — daha azında "kapanan" şekil kendi üstüne katlanmış bir çizgidir.)
        //
        // TAM ÇAKIŞMA şartı (snap ucu oraya oturttuysa). Mesafe eşiği DENENDİ ve
        // ELENDİ: dokunma yarıçapı (~22 px) içinde kapatmak, DIN rayı kesitinde 1
        // birimlik flanş ucunu (o zoom'da 18 px) yutup profili bir kenar eksik
        // kapatıyordu. Snap kapalıyken yakına bırakılan uç eskisi gibi açık kalır.
        pendingClose = false;
        if (firstLine != nullptr && segmentCount >= 2) {
            const double sx = firstLine->x1, sy = firstLine->y1;
            const double eps = 1e-6 * (1.0f + std::fabs(sx) + std::fabs(sy));
            if (std::fabs(outSnapResult.x - sx) <= eps && std::fabs(outSnapResult.y - sy) <= eps)
                pendingClose = true;
        }
        pendingStartX = chainStart.x;
        pendingStartY = chainStart.y;
        pendingEndX = outSnapResult.x;
        pendingEndY = outSnapResult.y;
        pendingThickness = thickness;
        pendingCreate = true;
        isActive = true;
        chainStart = {pendingEndX, pendingEndY};
    }
}

void PolylineDrawTool::cancel() {
    // Sadece yarım kalan SÜRÜKLEMEyi iptal eder (örn. pinch-zoom başlangıcı) —
    // zaten oluşturulmuş segmentler ve zincirin devamı (isActive/lastLine/
    // chainStart) etkilenmez, cancelActiveGesture ile aynı ilke.
    isDrawing = false;
    hasPreview = false;
    pendingCreate = false;
    pendingClose = false;
}

void PolylineDrawTool::onSceneReplaced() {
    cancel();
    isActive = false;
    lastLine = nullptr;
    firstLine = nullptr;      // lastLine ile aynı gerekçe: Geri Al sonrası sarkan işaretçi
    segmentCount = 0;
    pendingClose = false;
}

void PolylineDrawTool::drawPreview(GLuint shaderProgram, ShapeBox* box) {
    if (pendingCreate) {
        Line* newLine = box->create_line(pendingStartX, pendingStartY,
                                         pendingEndX, pendingEndY,
                                         pendingThickness, 0.7f, 0.7f, 0.7f);
        if (lastLine != nullptr) {
            box->linkCoincident(lastLine, END_POINT, newLine, START_POINT);
        }
        if (pendingClose && firstLine != nullptr) {
            box->linkCoincident(newLine, END_POINT, firstLine, START_POINT);
        }
        box->reloadGPU();
        box->pushState();
        pendingCreate = false;
        if (pendingClose) {          // kapalı profil tamam: zincir biter
            pendingClose = false;
            isActive = false;
            lastLine = nullptr;
            firstLine = nullptr;
            segmentCount = 0;
        } else {
            if (firstLine == nullptr) firstLine = newLine;
            lastLine = newLine;
            segmentCount++;
        }
    }

    if (!hasPreview) {
        if (previewLine != nullptr) {
            delete previewLine;
            previewLine = nullptr;
        }
        return;
    }

    if (previewLine == nullptr) {
        previewLine = new Basic_Line(chainStart.x, chainStart.y,
                                     currentWorldPos.x, currentWorldPos.y,
                                     previewThickness, 1.0f, 1.0f, 0.0f);
        previewLine->setupGPU();
    } else {
        previewLine->updateGeometry(chainStart.x, chainStart.y,
                                    currentWorldPos.x, currentWorldPos.y);
    }
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    previewLine->draw(shaderProgram);
}

void PolylineDrawTool::resetPreview() {
    // Araç değişiminde çağrılır — TÜM oturumu sonlandırır (yarım-drag iptalinin
    // aksine, zincirin devamını da sıfırlar).
    hasPreview = false;
    isDrawing = false;
    pendingCreate = false;
    isActive = false;
    lastLine = nullptr;
    firstLine = nullptr;
    segmentCount = 0;
    pendingClose = false;
    if (previewLine != nullptr) {
        delete previewLine;
        previewLine = nullptr;
    }
}
