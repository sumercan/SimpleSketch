#include "DrawingManager.h"
#include "../rendering/AimRenderer.h"
#include <cmath>
#include "../storage/HistoryManager.h"
#include "../storage/ShapeRepository.h"
#include "../rendering/ConstraintRenderer.h"
#include "../utils/Utils.h"
#include "../rendering/Text7SegmentRenderer.h"
#include <GLES3/gl3.h>

DrawingManager::DrawingManager(ShapeBox* box) {
    this->box = box;
    lastSnapResult = {0.0, 0.0, SnapManager::SNAP_NONE};
    activeTool = &lineTool;
    currentDrawShape = SHAPE_LINE;
}

void DrawingManager::setDrawShape(DrawShape shape) {
    if (activeTool != nullptr) {
        activeTool->resetPreview();
        activeTool->cancel();
    }
    currentDrawShape = shape;
    forgetDrawn();
    switch (shape) {
        case SHAPE_POINT:
            activeTool = &pointTool;
            break;
        case SHAPE_LINE:
            activeTool = &lineTool;
            break;
        case SHAPE_ARC:
            activeTool = &arcTool;
            break;
        case SHAPE_RING:
            activeTool = &ringTool;
            break;
        case SHAPE_RECT:
            activeTool = &rectTool;
            break;
        case SHAPE_POLYLINE:
            activeTool = &polylineTool;
            break;
        case SHAPE_POLYGON:
            activeTool = &polygonTool;
            break;
        case SHAPE_ELLIPSE:
            activeTool = &ellipseTool;
            break;
    }
    lastSnapResult.type = SnapManager::SNAP_NONE;
    aiming = aimFlow = false;
    clearSnapState();
}

void DrawingManager::setPolygonSides(int sides) {
    polygonTool.setSides(sides);
}

// Yeni çizim hareketinin başında snap hedeflerini tazele (konumlar ve kimlikler AYNI kaynaktan, aynı sırada).
void DrawingManager::refreshSnapTargets() {
    if (!snapManager.enabled) return;
    snapRefs = CoincidentConstraint::getAllGripRefs(box);
    snapGrips.clear();
    for (const auto& g : snapRefs) snapGrips.push_back({g.x, g.y});
    // Gövde / teğet hedefleri (2. aşama): görünür çizgi, daire, yay (elips yok — en yakın noktası yinelemeli).
    snapCurves.clear(); snapCurveShapes.clear();
    for (Shape* sh : box->shapes) {
        if (!sh->isVisible()) continue;
        const IntersectionData d = sh->getIntersectionData();
        if (d.category == CAT_LINE)      snapCurves.push_back({0, d.line.x1, d.line.y1, d.line.x2, d.line.y2, 0.0});
        else if (d.category == CAT_RING) snapCurves.push_back({1, d.ring.cx, d.ring.cy, d.ring.radius, 0.0, 0.0});
        else if (d.category == CAT_ARC)  snapCurves.push_back({2, d.arc.cx, d.arc.cy, d.arc.radius, d.arc.startAngle, d.arc.sweepAngle});
        else continue;
        snapCurveShapes.push_back(sh);
    }
}

void DrawingManager::handleDrawTouch(int action, float worldX, float worldY,
                                     float thickness, float zoomLevel) {
    lastZoomLevel = zoomLevel;

    if (action == ACTION_DOWN) refreshSnapTargets();
    snapManager.activeCurves = snapManager.enabled ? &snapCurves : nullptr;
    snapManager.activeAllowTangent = (currentDrawShape == SHAPE_LINE || currentDrawShape == SHAPE_POLYLINE);

    // Yeni jest: çoklu çizgi DIŞINDAKİ araçlarda önceki (şekil üretmemiş) jestin kesinleşen yakalamaları atılır — önizleme
    // karesi ekranda kalmasın, sonraki şekle yanlışlıkla uygulanmasın. Çoklu çizgide köşeler dokunuşlar arasında taşınır.
    // ÇOK JESTLİ ŞEKİL YARIDAYSA (yay: merkez dokunuşundan sonra başlangıç → bitiş jesti) SİLİNMEZ (2026-11-18,
    // emülatörde: Snap açıkken orijine konan yay merkezi Çakışık almıyordu — merkezin hedefi ikinci jestin inişinde
    // atılıyordu).
    // Bu olaydan önceki araç durumu: aşağıda "bu kalkış YENİ bir bekleyen oluşturma mı" ayrımı için.
    const bool hadPending = activeTool && activeTool->hasPendingCreate();
    const bool wasContinuing = activeTool && activeTool->continuesGesture();
    if (action == ACTION_DOWN && currentDrawShape != SHAPE_POLYLINE && !wasContinuing) {
        committedSnaps.clear(); committedOrtho = false; firstFix = FirstFix();
    }

    if (activeTool != nullptr) {
        lastSnapResult.gripIndex = -1; lastSnapResult.ortho = false;
        // Bu olayda snap uygulamayan araç adımı (ör. yay merkezinin kalkışı) önceki sonucu YENİDEN kaydetmesin.
        lastSnapResult.kind = SnapManager::SNAP_NONE;
        activeTool->onTouch(action, worldX, worldY, thickness, zoomLevel,
                            snapManager, snapGrips, lastSnapResult);
    }
    lastSnapAction = action;
    // Kesinleşen noktalar (iniş / kalkış): uca yakalandıysa hedefi kaydet; kalkışta ortho'yu kaydet. MOVE geçicidir.
    if (action == ACTION_DOWN || action == ACTION_UP) {
        commitSnap(lastSnapResult);
        if (action == ACTION_UP) committedOrtho = lastSnapResult.ortho;
    }
    // Bekleyen oluşturma (şekil bir sonraki karede oluşur): hedefler o şekle ayrılır — araya inen dokunuş silemesin.
    // Araç bekleyen oluşturmayı yeni inişte bıraktıysa (çizgi, daire…: tek yuvalı) ayrılan hedefler de gider.
    // YENİ bekleyen oluşturma: önceden yoktu, ya da çok jestli şekil bu kalkışta tamamlandı (yay: yarıda → değil; tek
    // yuvayı ezer, ezilen yayın hedefleri de gider). Yalnız merkezi koyan kalkış bekleyen yayın hedeflerine DOKUNMAZ.
    if (activeTool != nullptr) {
        const bool newPending = activeTool->hasPendingCreate() && (!hadPending || (wasContinuing && !activeTool->continuesGesture()));
        if (action == ACTION_UP && newPending) {
            pendingSnaps = std::move(committedSnaps); pendingOrtho = committedOrtho; pendingFix = firstFix;
            committedSnaps.clear(); committedOrtho = false; firstFix = FirstFix();
        } else if (!activeTool->hasPendingCreate()) {
            pendingSnaps.clear(); pendingOrtho = false; pendingFix = FirstFix();
        }
    }
}

void DrawingManager::aim(int phase, float worldX, float worldY, float thickness, float zoomLevel) {
    if (activeTool == nullptr) return;
    lastZoomLevel = zoomLevel;
    if (phase == AIM_ABORT) {   // ikinci parmak (yakınlaştırma): konan noktalar kalır
        if (aiming && placedPoints() > 0) activeTool->restartStep();
        aiming = false;
        lastSnapResult.type = SnapManager::SNAP_NONE;
        return;
    }
    if (phase == AIM_TAP) {
        aim(AIM_BEGIN, worldX, worldY, thickness, zoomLevel);
        // Son konan noktaya yeniden dokunmak çoklu çizgiyi bitirir (çift dokunuş da buna düşer).
        const glm::dvec2 last = polylineTool.lastPlaced();
        polylineTool.setEndsChain(std::hypot(worldX - last.x, worldY - last.y) * zoomLevel <= 8.0 ? 1 : 0);
        phase = AIM_PLACE;
    } else {
        polylineTool.setEndsChain(0);
    }

    const bool polyline = currentDrawShape == SHAPE_POLYLINE;
    if (phase == AIM_BEGIN) {
        aiming = aimFlow = true;
        refreshSnapTargets();
        if (polyline && polylineTool.chainActive() && !polylineTool.segmentOpen()) {
            const glm::dvec2 end = polylineTool.lastPlaced();
            handleDrawTouch(ACTION_DOWN, (float)end.x, (float)end.y, thickness, zoomLevel);
        } else if (placedPoints() > 0) {
            activeTool->restartStep();
        }
    }
    if (!aiming) return;

    const int placed = placedPoints();
    const bool startsGesture = placed == 0 || (currentDrawShape == SHAPE_ARC && placed == 1);   // nokta araçta İNİŞLE konur
    const auto preview = [&] {
        if (placed == 0) {      // araç daha başlamadı: yalnız yakalama önizlemesi
            snapManager.activeCurves = snapManager.enabled ? &snapCurves : nullptr;
            snapManager.activeAllowTangent = false;
            lastSnapResult = snapManager.apply(worldX, worldY, snapGrips, false, 0.0, 0.0, zoomLevel);
        } else {
            handleDrawTouch(ACTION_MOVE, worldX, worldY, thickness, zoomLevel);
        }
        if (startsGesture) lastSnapAction = ACTION_DOWN;    // simge: bu nokta bir uç olacak (previewWillBeGrip)
        const bool snapped = lastSnapResult.type != SnapManager::SNAP_NONE;
        aimX = snapped ? lastSnapResult.x : worldX;
        aimY = snapped ? lastSnapResult.y : worldY;
    };
    if (phase != AIM_PLACE) { preview(); return; }

    // Son noktanın üstüne konan nokta sıfır boylu şekil olurdu: konan noktalar atılmaz, yeni nokta beklenir (araçların
    // eşiğiyle aynı, 1 birim). Çoklu çizgide aynı hareket zinciri bitirir.
    if (placed > 0 && !polyline) {
        preview();
        const glm::dvec2 last = activeTool->lastPlaced();
        if (std::hypot(aimX - last.x, aimY - last.y) < 1.0) { aim(AIM_ABORT, worldX, worldY, thickness, zoomLevel); return; }
    }
    aiming = false;
    if (startsGesture) {
        handleDrawTouch(ACTION_DOWN, worldX, worldY, thickness, zoomLevel);
        // Tek dokunuşluk adımlar: Nokta oluşur, yayın merkezi yerinde kalır.
        if (currentDrawShape == SHAPE_POINT || (currentDrawShape == SHAPE_ARC && placed == 0))
            handleDrawTouch(ACTION_UP, worldX, worldY, thickness, zoomLevel);
    } else {
        handleDrawTouch(ACTION_UP, worldX, worldY, thickness, zoomLevel);
    }
    lastSnapResult.type = SnapManager::SNAP_NONE;
}

void DrawingManager::fixFirstPoint(double x, double y) {
    if (!firstPointFree()) return;
    activeTool->movePlaced(x, y);
    firstFix = {true, x, y};
}

// Yeni şeklin ilk noktasındaki uç (çizgi başı, daire merkezi, dikdörtgenin o köşesi) yazılan koordinata sabitlenir.
void DrawingManager::applyFirstFix(size_t firstNew) {
    for (size_t i = firstNew; i < box->shapes.size(); ++i) {
        std::vector<BasicShape*> pts, bodies;
        box->shapes[i]->getSubShapes(pts, bodies);
        for (BasicShape* p : pts) {
            double x, y;
            if (!p || !box->getGripPosition(box->shapes[i], p->shape_type, x, y) ||
                std::hypot(x - pendingFix.x, y - pendingFix.y) > 1e-6) continue;
            if (box->addFixedPoint(box->shapes[i], p->shape_type, pendingFix.x, pendingFix.y)) { box->reloadGPU(); box->pushState(); }
            return;
        }
    }
}

void DrawingManager::commitSnap(const SnapManager::SnapResult& r) {
    ShapeRepository::SnapTarget t;
    t.x = r.x; t.y = r.y;
    switch (r.kind) {
        case SnapManager::SNAP_POINT:
            if (r.gripIndex < 0 || r.gripIndex >= (int)snapRefs.size()) return;
            t.kind = ShapeRepository::SnapTarget::GRIP;
            t.shape = snapRefs[(size_t)r.gripIndex].shape; t.part = snapRefs[(size_t)r.gripIndex].part;
            break;
        case SnapManager::SNAP_AXIS:
            t.kind = ShapeRepository::SnapTarget::AXIS;
            t.axis = (r.axis == 1) ? CMC_AXIS_X : CMC_AXIS_Y;
            break;
        case SnapManager::SNAP_BODY:
        case SnapManager::SNAP_TANGENT:
            if (r.curveIndex < 0 || r.curveIndex >= (int)snapCurveShapes.size()) return;
            t.kind = (r.kind == SnapManager::SNAP_BODY) ? ShapeRepository::SnapTarget::BODY : ShapeRepository::SnapTarget::TANGENT;
            t.shape = snapCurveShapes[(size_t)r.curveIndex];
            break;
        default:
            return;
    }
    committedSnaps.push_back(t);
}

// Önizleme dürüst olsun: parmağın altındaki nokta OLUŞACAK şeklin bir ucu olacaksa simge gösterilir. İniş noktası her
// araçta bir uçtur (başlangıç / köşe / merkez); sürüklenen nokta yalnız çizgi, çoklu çizgi ve dikdörtgende uçtur
// (daire / elips / çokgende yarıçapı, yayda ara noktayı belirler).
bool DrawingManager::previewWillBeGrip() const {
    if (lastSnapAction == ACTION_DOWN) return true;
    return currentDrawShape == SHAPE_LINE || currentDrawShape == SHAPE_POLYLINE || currentDrawShape == SHAPE_RECT;
}

bool DrawingManager::idleForRecording() const {
    const IDrawTool* tools[] = {&pointTool, &lineTool, &arcTool, &ringTool,
                                &rectTool, &polylineTool, &polygonTool, &ellipseTool};
    for (const IDrawTool* t : tools) if (t->holdsState()) return false;
    // committedSnaps (çoklu çizgide jestler arası taşınır) parça başlığına yazıldığı için engel değil (carriedSnaps).
    return touchQueue.empty() && pendingSnaps.empty() && !pendingOrtho;
}

void DrawingManager::cancelDraw() {
    if (activeTool != nullptr) {
        activeTool->cancel();
    }
    lastSnapResult.type = SnapManager::SNAP_NONE;
    aiming = aimFlow = false;
    clearSnapState();
}

void DrawingManager::abandonShape() {
    if (activeTool->hasPendingCreate()) return;     // son parça sıradaki karede oluşacak
    activeTool->onSceneReplaced();                  // GL çağrısı yok: arayüz thread'inden gelinir
    cancelDraw();
}

void DrawingManager::onSceneReplaced() {
    IDrawTool* tools[] = {&pointTool, &lineTool, &arcTool, &ringTool,
                          &rectTool, &polylineTool, &polygonTool, &ellipseTool};
    for (IDrawTool* t : tools) t->onSceneReplaced();
    forgetDrawn();
    lastSnapResult.type = SnapManager::SNAP_NONE;
    aiming = aimFlow = false;
    clearSnapState(); snapRefs.clear(); snapGrips.clear();
}

// ── Snap göstergesi: snap noktasına çapraz (crosshair) çiz ──────────────────
void DrawingManager::drawSnapIndicator(GLuint shaderProgram) {
    // Jestin daha önce KESİNLEŞEN yakalamaları (ör. çizginin başlangıç ucu): parmak başka yere kaysa da simgeleri kalır
    // (emülatörde görüldü: yalnız o anki yakalama çizildiği için başlangıçtaki kare sürükleme başlayınca kayboluyordu).
    auto icon = [&](int kind, float px, float py) {   // kind: SnapTarget::Kind
        if (kind == ShapeRepository::SnapTarget::BODY) ConstraintRenderer::drawPointOnShapeIcon(px, py, lastZoomLevel);
        else if (kind == ShapeRepository::SnapTarget::TANGENT) {
            ConstraintRenderer::drawTangentIcon(px, py, lastZoomLevel);
            ConstraintRenderer::drawPointOnShapeIcon(px, py, lastZoomLevel);
        } else ConstraintRenderer::drawCoincidentIcon(px, py, lastZoomLevel);
    };
    auto drawCommitted = [&](const ShapeRepository::SnapTarget& c) {
        double tx = c.x, ty = c.y;
        if (c.kind == ShapeRepository::SnapTarget::GRIP) {
            tx = 0.0; ty = 0.0;
            if (c.shape && !box->getGripPosition(c.shape, c.part, tx, ty)) return;
        }
        icon(c.kind, (float)tx, (float)ty);
    };
    for (const auto& c : committedSnaps) drawCommitted(c);
    for (const auto& c : pendingSnaps) drawCommitted(c);
    if (lastSnapResult.type == SnapManager::SNAP_NONE) return;

    float cr, cg, cb;
    switch (lastSnapResult.type) {
        case SnapManager::SNAP_POINT: cr = 1.0f; cg = 1.0f; cb = 0.0f; break; // sarı
        case SnapManager::SNAP_ORTHO: cr = 1.0f; cg = 0.0f; cb = 1.0f; break; // magenta
        case SnapManager::SNAP_GRID:  cr = 0.4f; cg = 0.7f; cb = 1.0f; break; // açık mavi
        case SnapManager::SNAP_AXIS:  cr = 1.0f; cg = 1.0f; cb = 0.0f; break; // sarı (uç gibi)
        case SnapManager::SNAP_BODY:  cr = 0.2f; cg = 0.9f; cb = 0.3f; break; // yeşil (nokta şekil üzerinde)
        case SnapManager::SNAP_TANGENT: cr = 0.0f; cg = 0.85f; cb = 0.85f; break; // camgöbeği (teğet)
        default:                      cr = 0.0f; cg = 1.0f; cb = 1.0f; break; // cyan = 45° açı snap
    }

    float s = 5.0f / lastZoomLevel; // çapraz kolunun dünya birimi cinsinden uzunluğu
    float x = static_cast<float>(lastSnapResult.x), y = static_cast<float>(lastSnapResult.y);
    float verts[] = {
        x - s, y, 0.f,  cr, cg, cb,  0.f, 0.f,
        x + s, y, 0.f,  cr, cg, cb,  0.f, 0.f,
        x, y - s, 0.f,  cr, cg, cb,  0.f, 0.f,
        x, y + s, 0.f,  cr, cg, cb,  0.f, 0.f,
    };

    GLuint tmpVAO, tmpVBO;
    glGenVertexArrays(1, &tmpVAO);
    glGenBuffers(1, &tmpVBO);
    glBindVertexArray(tmpVAO);
    glBindBuffer(GL_ARRAY_BUFFER, tmpVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(verts), verts, GL_STREAM_DRAW);
    int stride = 8 * sizeof(float);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);

    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsSelected"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstrained"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstruction"), 0);
    glDrawArrays(GL_LINES, 0, 4);

    glBindVertexArray(0);
    glDeleteVertexArrays(1, &tmpVAO);
    glDeleteBuffers(1, &tmpVBO);

    // Otomatik kısıt ÖNİZLEMESİ (2026-11-17): parmak kalkınca kurulacak kısıtın simgesi şimdiden.
    if (previewWillBeGrip()) {
        switch (lastSnapResult.type) {
            case SnapManager::SNAP_POINT:
            case SnapManager::SNAP_AXIS:    icon(ShapeRepository::SnapTarget::GRIP, x, y); break;
            case SnapManager::SNAP_BODY:    icon(ShapeRepository::SnapTarget::BODY, x, y); break;
            case SnapManager::SNAP_TANGENT: icon(ShapeRepository::SnapTarget::TANGENT, x, y); break;
            default: break;
        }
    }
    if ((lastSnapResult.type == SnapManager::SNAP_ORTHO || lastSnapResult.type == SnapManager::SNAP_ANGLE) && lastSnapResult.ortho &&
        (currentDrawShape == SHAPE_LINE || currentDrawShape == SHAPE_POLYLINE)) {
        const float mx = 0.5f * (x + (float)lastSnapResult.ox), my = 0.5f * (y + (float)lastSnapResult.oy);
        const bool horiz = std::fabs(lastSnapResult.y - lastSnapResult.oy) <= std::fabs(lastSnapResult.x - lastSnapResult.ox);
        const float off = 6.0f / lastZoomLevel;
        ConstraintRenderer::drawHVIcon(horiz, horiz ? mx : mx + off, horiz ? my + off : my, lastZoomLevel);
    }
}

// Parmak modunun işaretleri: konmuş son nokta (küçük kare) ve nişan artısı. Artının ortası boş: altındaki çizim görünsün.
void DrawingManager::drawAim(GLuint shaderProgram) {
    if (!aimFlow) return;
    std::vector<float> v;
    if (placedPoints() > 0) {
        const glm::dvec2 p = activeTool->lastPlaced();
        AimRenderer::square(v, p.x, p.y, 1.8 / lastZoomLevel);
    }
    if (aiming) AimRenderer::cross(v, aimX, aimY, lastZoomLevel);
    AimRenderer::draw(shaderProgram, v);
}

void DrawingManager::drawPreview(GLuint shaderProgram) {
    if (activeTool != nullptr) {
        // Şekil oluşturma (araçlar parmak kalkınca burada oluşturur) + otomatik kısıtlar TEK geri alma adımı.
        const size_t before = box->shapes.size();
        const int pushed0 = box->history.suppressedPushes;
        {
            HistoryBatch batch(box->history);
            activeTool->drawPreview(shaderProgram, box);
            if (box->shapes.size() > before) {
                drawn.clear();
                if (currentDrawShape == SHAPE_POINT || currentDrawShape == SHAPE_LINE || currentDrawShape == SHAPE_RING) drawn = {box->shapes[before]};
                else if (currentDrawShape == SHAPE_RECT && box->shapes.size() >= before + 4)
                    drawn = {box->shapes[before + 2], box->shapes[before + 3]};     // create_rect sırası: üst, sağ, alt, sol
                if (constructionMode)
                    for (size_t i = before; i < box->shapes.size(); ++i) box->shapes[i]->isConstruction = true;
                if (pendingFix.on) applyFirstFix(before);
                if (!pendingSnaps.empty() || pendingOrtho)
                    if (ShapeRepository::applySnapConstraints(box, before, pendingSnaps, pendingOrtho) > 0) box->reloadGPU();
                pendingSnaps.clear(); pendingOrtho = false; pendingFix = FirstFix();
            } else if (!activeTool->hasPendingCreate()) {
                pendingSnaps.clear(); pendingOrtho = false; pendingFix = FirstFix();   // oluşturma reddedildi (ör. sıfır boylu yay)
            }
        }
        if (box->history.suppressedPushes != pushed0) box->pushState();
    }
    drawSnapIndicator(shaderProgram);
    drawAim(shaderProgram);
}
