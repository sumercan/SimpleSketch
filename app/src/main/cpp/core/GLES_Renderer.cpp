#include "../constraints/ConstraintVisibility.h"
#include "GLES_Renderer.h"
#include "../utils/CanvasTheme.h"
#include "../constraints/ConstraintList.h"
#include "../rendering/DimensionLabelLayout.h"
#include "../constraints/solver/ConstraintSolver.h"
#include "../storage/ShapeRepository.h"
#include "../utils/DisplayFormat.h"
#include "../constraints/types/AngleConstraint.h"
#include "ModeDispatcher.h"
#include "../rendering/AimRenderer.h"
#include <android/log.h>
#include "../utils/Utils.h"
#include "../rendering/AxisAndGridRenderer.h"
#include "../rendering/ConstraintRenderer.h"
#include "../rendering/ConstraintHitTester.h"
#include "../rendering/Text7SegmentRenderer.h"
#include "../editing/CornerArtifacts.h"
#include "../editing/ArrayTool.h"
#include "../editing/RotateTool.h"
#include "../utils/Geometry.h"
#include <algorithm>
#include <limits>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include "../utils/Lang.h"

#define WORLD_SIZE 200.0f

glm::mat4 viewMatrix = glm::mat4(1.0f);
glm::mat4 modelMatrix = glm::mat4(1.0f);
glm::mat4 projectionMatrix = glm::mat4(1.0f);

GLESRenderer::GLESRenderer(AAssetManager* asset, ShapeBox* sBox) : shaderProgram(0) {
    this->assetManager = asset;
    this->box = sBox;
    this->inputHandler = new InputHandler(sBox);
    this->drawingManager = new DrawingManager(sBox);
    // Pointer'ları temizle
    this->intersectionShape1 = nullptr;
    this->intersectionShape2 = nullptr;
}

GLESRenderer::~GLESRenderer() {
    shaderProgram = 0;
    delete inputHandler;
    delete drawingManager;
}

void GLESRenderer::onSurfaceCreated() {
    LOGD("GLESRenderer::onSurfaceCreated start.");
    // Yeni GL bağlamı: şekillerin eski VAO / VBO id'leri artık geçersiz — silinmeden unutulur (bkz. BasicShape::releaseGPU).
    BasicShape::onNewGLContext();
    cameraPos = glm::vec2(0.0f, 0.0f);
    viewMatrix = glm::mat4(1.0f);
    modelMatrix = glm::mat4(1.0f);
    projectionMatrix = glm::mat4(1.0f);
    zoomLevel = 1.f;
    unitsToPixels = 1.f;
    globalThickness = 1.f;
    worldSize = WORLD_SIZE;
    currentMode = DrawMode::SELECT;

    std::string vShader = Utils::readShaderFromAssets(assetManager, "shaders/vertex.glsl");
    std::string fShader = Utils::readShaderFromAssets(assetManager, "shaders/fragment.glsl");
    if (vShader.empty() || fShader.empty()) {
        LOGE("Shader icerigi bos!");
        return;
    }
    this->shaderProgram = Utils::loadShaderProgram(vShader.c_str(), fShader.c_str());

    setupAxes();
    LOGD("GLESRenderer::onSurfaceCreated end.");
}

void GLESRenderer::setupAxes() {
    AxisAndGridRenderer::setup(axisVAO, axisVBO, originVAO, originVBO);
}

void GLESRenderer::drawAxes() {
    AxisAndGridRenderer::draw(shaderProgram, axisVAO, originVAO,
                              axisXSelected, axisYSelected, originSelected, unitsToPixels, globalThickness);
}

// Kutu Seçimi'nin canlı önizleme çerçevesi — DrawingManager::drawSnapIndicator ile AYNI
// "geçici VAO/VBO, ham glDrawArrays" deseni (performans-kritik değil, sadece sürükleme
// sırasında aktif). Turuncu (seçim rengiyle tutarlı, bkz. vertex.glsl uIsSelected).
void GLESRenderer::drawBoxSelectPreview() {
    if (!boxSelectActive) return;

    float x0 = boxSelectStartX, y0 = boxSelectStartY;
    float x1 = boxSelectCurX,   y1 = boxSelectCurY;
    float cr = 1.0f, cg = 0.5f, cb = 0.0f; // turuncu — seçim rengiyle tutarlı

    float verts[] = {
        x0, y0, 0.f,  cr, cg, cb,  0.f, 0.f,
        x1, y0, 0.f,  cr, cg, cb,  0.f, 0.f,
        x1, y0, 0.f,  cr, cg, cb,  0.f, 0.f,
        x1, y1, 0.f,  cr, cg, cb,  0.f, 0.f,
        x1, y1, 0.f,  cr, cg, cb,  0.f, 0.f,
        x0, y1, 0.f,  cr, cg, cb,  0.f, 0.f,
        x0, y1, 0.f,  cr, cg, cb,  0.f, 0.f,
        x0, y0, 0.f,  cr, cg, cb,  0.f, 0.f,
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
    glDrawArrays(GL_LINES, 0, 8);

    glBindVertexArray(0);
    glDeleteVertexArrays(1, &tmpVAO);
    glDeleteBuffers(1, &tmpVBO);
}

void GLESRenderer::onSurfaceChanged(int width, int height) {
    if (height <= 0) height = 1;
    screenWidth = (float)width;
    screenHeight = (float)height;

    float screenAspectRatio = screenWidth / screenHeight;
    if (width <= height) {
        viewWidth = worldSize;
        viewHeight = worldSize / screenAspectRatio;
    } else {
        viewHeight = worldSize;
        viewWidth = worldSize * screenAspectRatio;
    }

    unitsToPixels = screenWidth / viewWidth;

    projectionMatrix = glm::ortho(
            -viewWidth / 2.0f, viewWidth / 2.0f,
            -viewHeight / 2.0f, viewHeight / 2.0f,
            -1.0f, 1.0f
    );
    updateViewMatrix();
    glViewport(0, 0, width, height);
}

void GLESRenderer::zoomToFit() {
    SceneLock lock(sceneMutex());   // sınır kutusu şekil listesini tarıyor
    if (!box || viewWidth <= 0.f || viewHeight <= 0.f) return;

    SceneBounds b = Geometry::shapesBounds(box->shapes);
    if (!b.valid) return;   // boş çizim: kamerayı oynatma
    // Sürüklenmiş ölçü çizgileri şeklin dışına taşar; onlar da sığsın.
    ConstraintHitTester::expandBoundsWithDimensions(box->geometricConstraints, b);

    cameraPos = glm::vec2((b.minX + b.maxX) * 0.5f, (b.minY + b.maxY) * 0.5f);

    float w = b.maxX - b.minX;
    float h = b.maxY - b.minY;

    // Kenar payı ORAN değil PİKSEL cinsinden.
    //
    // NEDEN (cihazda görüldü, "flanş" projesi): ölçü çizgileri ve etiketleri şeklin
    // sınır kutusunun DIŞINA, ZOOM'DAN BAĞIMSIZ sabit bir PİKSEL mesafesine çizilir
    // (kLengthDimOffPx / zoom + 7-segment metin genişliği). Oransal bir pay
    // (%15 gibi) bunu telefonun dar kenarında karşılamıyordu: "60" ölçüsü ekranın
    // sağında kesiliyordu. Piksel payı hem dar hem geniş ekranda aynı boşluğu
    // bırakır.
    //
    // Dikey pay daha büyük: üstte durum çubuğu, altta araç çubuğu tuvalin ÜSTÜNÜ
    // örtüyor (GLSurfaceView tam ekran, BottomAppBar onun üzerinde duruyor).
    const float kPadX = 120.0f;
    const float kPadY = 200.0f;
    // Çok küçük ekranda pay her şeyi yiyip zoom'u sıfıra indirmesin.
    float usableW = std::max(screenWidth  - 2.f * kPadX, screenWidth  * 0.5f);
    const float freeH = screenHeight - bottomInset;   // alttaki panelin üstünde kalan
    float usableH = std::max(freeH - 2.f * kPadY, freeH * 0.5f);

    // Tek nokta ya da tek bir yatay/dikey çizgi: o eksende sığdıracak bir ölçü yok.
    // Sadece diğer eksene bak; ikisi de sıfırsa (tek nokta) zoom'a hiç dokunma,
    // yalnızca ortala — aksi halde sonsuz yakınlaştırma çıkardı.
    const float kEps = 1e-4f;
    bool hasW = w > kEps, hasH = h > kEps;
    if ((hasW || hasH) && unitsToPixels > 0.f) {
        // Dünya birimi başına piksel = unitsToPixels * zoom.
        float zoom = hasW ? usableW / (w * unitsToPixels)
                          : std::numeric_limits<float>::max();
        if (hasH) zoom = std::min(zoom, usableH / (h * unitsToPixels));
        zoomLevel = std::max(inputHandler->MIN_ZOOM, std::min(zoom, inputHandler->MAX_ZOOM));
    }
    if (unitsToPixels > 0.f) cameraPos.y -= bottomInset * 0.5f / (unitsToPixels * zoomLevel);

    updateViewMatrix();
}

void GLESRenderer::setBottomInset(float px) {
    SceneLock lock(sceneMutex());
    if (!std::isfinite(px) || px < 0.f || px >= screenHeight || unitsToPixels <= 0.f || px == bottomInset) return;
    cameraPos.y -= (px - bottomInset) * 0.5f / (unitsToPixels * zoomLevel);
    bottomInset = px;
    updateViewMatrix();
}

void GLESRenderer::resetView() {
    SceneLock lock(sceneMutex());
    cameraPos = glm::vec2(0.0f, 0.0f);
    zoomLevel = 1.f;
    if (unitsToPixels > 0.f) cameraPos.y -= bottomInset * 0.5f / unitsToPixels;
    updateViewMatrix();
}

bool GLESRenderer::getRulerView(double out[5]) const {
    if (viewWidth <= 0.f || viewHeight <= 0.f || screenWidth <= 0.f || screenHeight <= 0.f) return false;
    // screenToWorld'ün tersi, dünya (0,0) için.
    const double pxPerUnit = (double)screenWidth / viewWidth * zoomLevel;
    out[0] = pxPerUnit;
    out[1] = screenWidth  * 0.5 - cameraPos.x * pxPerUnit;
    out[2] = screenHeight * 0.5 + cameraPos.y * pxPerUnit;
    out[3] = SnapManager::computeGridSpacing(zoomLevel);
    out[4] = (zoomLevel == 1.f && cameraPos.x == 0.f && cameraPos.y == 0.f) ? 1.0 : 0.0;   // yeni çizimin ilk görünümü
    return true;
}

void GLESRenderer::updateViewMatrix() {
    viewMatrix = glm::mat4(1.0f);
    viewMatrix = glm::scale(viewMatrix, glm::vec3(zoomLevel, zoomLevel, 1.0f));
    viewMatrix = glm::translate(viewMatrix, glm::vec3(-cameraPos.x, -cameraPos.y, 0.0f));
}

void GLESRenderer::screenToWorld(float screenX, float screenY, float& worldX, float& worldY) {
    float ndcX = (screenX / screenWidth) * 2.0f - 1.0f;
    float ndcY = 1.0f - (screenY / screenHeight) * 2.0f;
    worldX = ndcX * (viewWidth / 2.0f);
    worldY = ndcY * (viewHeight / 2.0f);
    worldX = (worldX / zoomLevel) + cameraPos.x;
    worldY = (worldY / zoomLevel) + cameraPos.y;
}

void GLESRenderer::handleTouch(int action, float x, float y) {
    SceneLock lock(sceneMutex());
    if (action == ACTION_DOWN) pickScale = aimPlacing ? kAimPickScale : 1.0f;

    lastTouchWasMiss = false;

    float worldX, worldY;
    screenToWorld(x, y, worldX, worldY);

    switch (currentMode) {
        case DRAW:
            drawingManager->endAimFlow();
            drawingManager->handleDrawTouch(action, worldX, worldY, globalThickness, zoomLevel);
            break;
        // SELECT artık eski PAN + MOVE modlarını da kapsıyor: bir nesneye/grip'e
        // dokunup sürüklemek onu taşır (eski MOVE), boş tuvale dokunup sürüklemek
        // görünümü kaydırır (eski PAN). Hangisi olduğuna DOWN anında, handleMove'un
        // kendi hit test'iyle karar veriliyor; sonraki MOVE/UP olayları aynı kararı
        // (inputHandler->activeSelection) kullanarak doğru handler'a yönleniyor.
        case SELECT:
            if (action == ACTION_DOWN) {
                inputHandler->handleMove(action, worldX, worldY, zoomLevel / pickScale, nextUpdate,
                                         multiDragPending, multiDragDX, multiDragDY);
                if (inputHandler->activeSelection.bShape != nullptr) {
                    pendingRemoveIntersections = inputHandler->activeSelection.bShape->parent;
                } else {
                    // Eksen ve orijin hit testi (önce orijin, sonra eksenler)
                    float tolerance = 3.0f / zoomLevel;
                    float distOrigin = std::sqrt(worldX * worldX + worldY * worldY);
                    if (distOrigin <= tolerance) {
                        originSelected = !originSelected;
                    } else if (std::abs(worldY) <= tolerance) {
                        axisXSelected = !axisXSelected;
                    } else if (std::abs(worldX) <= tolerance) {
                        axisYSelected = !axisYSelected;
                    } else {
                        // Gerçekten boş alan: kaydırmaya başla (eski PAN modunun davranışı)
                        inputHandler->handlePan(action, x, y, screenWidth, screenHeight,
                                                viewWidth, viewHeight, zoomLevel, cameraPos,
                                                [this]() { updateViewMatrix(); });
                    }
                }
            } else if (inputHandler->activeSelection.bShape != nullptr) {
                inputHandler->handleMove(action, worldX, worldY, zoomLevel, nextUpdate,
                                         multiDragPending, multiDragDX, multiDragDY);
                if (action == ACTION_UP && inputHandler->lastMovedShape != nullptr) {
                    pendingRecalcIntersections = inputHandler->lastMovedShape;
                    inputHandler->lastMovedShape = nullptr;
                }
            } else {
                inputHandler->handlePan(action, x, y, screenWidth, screenHeight,
                                        viewWidth, viewHeight, zoomLevel, cameraPos,
                                        [this]() { updateViewMatrix(); });
            }
            break;
        case INTERSECTION:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleIntersectionMode(this, action, worldX, worldY);
            }
            break;
        case COINCIDENT:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleCoincidentMode(this, action, worldX, worldY);
            }
            break;
        case HORIZONTAL:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleGeometricConstraintMode(this, worldX, worldY, GC_HORIZONTAL);
            }
            break;
        case VERTICAL:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleGeometricConstraintMode(this, worldX, worldY, GC_VERTICAL);
            }
            break;
        case PARALLEL:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handlePairConstraintMode(this, worldX, worldY, GC_PARALLEL);
            }
            break;
        case EQUAL_LENGTH:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handlePairConstraintMode(this, worldX, worldY, GC_EQUAL_LENGTH);
            }
            break;
        case TANGENT:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handlePairConstraintMode(this, worldX, worldY, GC_TANGENT);
            }
            break;
        case EQUAL_RADIUS:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handlePairConstraintMode(this, worldX, worldY, GC_EQUAL_RADIUS);
            }
            break;
        case CONCENTRIC:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handlePairConstraintMode(this, worldX, worldY, GC_CONCENTRIC);
            }
            break;
        case FIXED_POINT:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleFixedPointMode(this, worldX, worldY);
            }
            break;
        case LENGTH:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleLengthMode(this, worldX, worldY);
            }
            break;
        case RADIUS:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleDimensionShapeMode(this, worldX, worldY, GC_RADIUS);
            }
            break;
        case DISTANCE_H:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleDimensionPairMode(this, worldX, worldY, GC_DISTANCE_H);
            }
            break;
        case DISTANCE_V:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleDimensionPairMode(this, worldX, worldY, GC_DISTANCE_V);
            }
            break;
        case ANGLE:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handleAngleMode(this, worldX, worldY);
            }
            break;
        case TRIM:
            if (action == ACTION_DOWN) {
                // lastTouchWasMiss AYARLANMAZ: TRIM yapışkan bir mod (bkz. DrawMode::TRIM
                // yorumu) — ıskalanan bir dokunuş moddan çıkarmamalı.
                ModeDispatcher::handleTrimMode(this, worldX, worldY);
            }
            break;
        case EXTEND:
            if (action == ACTION_DOWN) {
                // TRIM gibi yapışkan mod
                ModeDispatcher::handleExtendMode(this, worldX, worldY);
            }
            break;
        case FILLET:
            if (action == ACTION_DOWN) {
                // Kırp/Uzat gibi yapışkan: ıskalanan dokunuş moddan çıkarmamalı
                ModeDispatcher::handleFilletMode(this, worldX, worldY);
            }
            break;
        case CHAMFER:
            if (action == ACTION_DOWN) {
                // Yuvarlat gibi yapışkan
                ModeDispatcher::handleChamferMode(this, worldX, worldY);
            }
            break;
        case OFFSET:
            if (action == ACTION_DOWN) {
                // Yapışkan: tek şekil seç, sonra mesafe dialogu
                ModeDispatcher::handleOffsetMode(this, worldX, worldY);
            }
            break;
        case MIRROR:
            if (action == ACTION_DOWN) {
                // Yapışkan: şekil → eksen, dialog yok
                ModeDispatcher::handleMirrorMode(this, worldX, worldY);
            }
            break;
        case SYMMETRIC:
            if (action == ACTION_DOWN) {
                // Üç adım: grip → grip → eksen. Dialog yok, kısıtlama anında kurulur.
                lastTouchWasMiss = !ModeDispatcher::handleSymmetricMode(this, worldX, worldY);
            }
            break;
        case ARRAY:
            if (action == ACTION_DOWN) {
                // Yapışkan: şekil → adım vektörü, sonra adet dialogu
                ModeDispatcher::handleArrayMode(this, worldX, worldY);
            }
            break;
        case ROTATE:
            if (action == ACTION_DOWN) {
                // Yapışkan: şekil → pivot, sonra açı dialogu
                ModeDispatcher::handleRotateMode(this, worldX, worldY);
            }
            break;
        case SCALE:
            if (action == ACTION_DOWN) {
                // Yapışkan: şekil → pivot, sonra katsayı dialogu
                ModeDispatcher::handleScaleMode(this, worldX, worldY);
            }
            break;
        case POINT_ON_SHAPE:
            if (action == ACTION_DOWN) {
                lastTouchWasMiss = !ModeDispatcher::handlePointOnShapeMode(this, worldX, worldY);
            }
            break;
        case DELETE_CONSTRAINT:
            if (action == ACTION_DOWN) {
                // TRIM gibi yapışkan: art arda birkaç kısıtlama silmek olağan,
                // ıskalanan dokunuş moddan çıkarmamalı.
                ModeDispatcher::handleDeleteConstraintMode(this, worldX, worldY);
            }
            break;
        case BOX_SELECT:
            // Çizim araçları gibi DOWN/MOVE/UP'ın ÜÇÜNE de ihtiyaç var (canlı önizleme
            // + bırakışta gerçek seçim) — diğer çoğu mod (sadece DOWN) gibi DEĞİL.
            // DOWN'da lastTouchWasMiss'i AÇIKÇA false yap — aksi halde ESKİ (bu moda
            // geçmeden ÖNCEKİ) bir "miss" bayrağı, kutu sürüklemesi BAŞLAMADAN Kotlin
            // tarafını SELECT'e geri düşürebilirdi (BOX_SELECT sticky-exempt DEĞİL,
            // tek-kullanımlık olduğu için — bkz. Kotlin'deki ACTION_UP'taki otomatik
            // exitToSelectMode çağrısı).
            if (action == ACTION_DOWN) lastTouchWasMiss = false;
            ModeDispatcher::handleBoxSelectMode(this, action, worldX, worldY);
            break;
    }
}

void GLESRenderer::aimTouch(int phase, float x, float y) {
    SceneLock lock(sceneMutex());
    lastTouchWasMiss = false;
    float worldX, worldY;
    screenToWorld(x, y, worldX, worldY);
    if (currentMode != DRAW) {
        if (currentMode == BOX_SELECT) return;      // sürüklemeyle çalışır
        if (currentMode == SELECT) { aimSelect(phase, x, y); return; }
        if (phase == DrawingManager::AIM_TAP) {         // kısa dokunuş: artı çıkmadı, parmağın altı
            pickAiming = false;
            handleTouch(ACTION_DOWN, x, y);
            return;
        }
        pickAiming = phase == DrawingManager::AIM_BEGIN || phase == DrawingManager::AIM_MOVE;
        pickScale = kAimPickScale;
        aimWorldX = worldX; aimWorldY = worldY;
        // Hiçbir şey parlamıyorsa kaldırmak hiçbir şey yapmaz: araçtan çıkarmaz, önceki adımın seçimini düşürmez.
        if (phase == DrawingManager::AIM_PLACE && ModeDispatcher::aimTarget(this, worldX, worldY).kind != AimTarget::NOTHING) {
            aimPlacing = true;
            handleTouch(ACTION_DOWN, x, y);
            aimPlacing = false;
        }
        return;
    }
    drawingManager->aim(phase, worldX, worldY, globalThickness, zoomLevel);
}

// Basılı tutma menüsündeki SEÇ (2026-12-23): dar yerdeki şekli ya da ucu artıyla seçer. Önceki seçim bırakılır.
void GLESRenderer::aimSelect(int phase, float x, float y) {
    pickAiming = phase == DrawingManager::AIM_BEGIN || phase == DrawingManager::AIM_MOVE;
    screenToWorld(x, y, aimWorldX, aimWorldY);
    if (phase != DrawingManager::AIM_PLACE && phase != DrawingManager::AIM_TAP) { pickScale = kAimPickScale; return; }
    pickScale = phase == DrawingManager::AIM_PLACE ? kAimPickScale : 1.0f;
    if (ModeDispatcher::aimTarget(this, aimWorldX, aimWorldY).kind == AimTarget::NOTHING) return;
    box->clearAllSelections();
    aimPlacing = phase == DrawingManager::AIM_PLACE;
    handleTouch(ACTION_DOWN, x, y);
    aimPlacing = false;
    handleTouch(ACTION_UP, x, y);
}

// TAŞI tutamağı: parmak tutamakta, şekil aynı miktarda kayar. (x, y) parmağın ekrandaki yeri.
void GLESRenderer::dragSelection(int action, float x, float y) {
    SceneLock lock(sceneMutex());
    if (currentMode != SELECT) return;
    float wx, wy;
    screenToWorld(x, y, wx, wy);
    if (action == ACTION_DOWN) {
        const SelectedPart p = ShapeRepository::selectedPart(box);
        if (p.count == 0 || p.derived) return;
        double gx = 0, gy = 0;
        const IntersectionData d = p.sel.bShape->parent->getIntersectionData();
        if (p.sel.part == BODY_LINE) { gx = (d.line.x1 + d.line.x2) / 2; gy = (d.line.y1 + d.line.y2) / 2; }
        else if (p.sel.part == BODY_ARC) {
            const double a = d.arc.startAngle + d.arc.sweepAngle / 2;
            gx = d.arc.cx + d.arc.radius * std::cos(a); gy = d.arc.cy + d.arc.radius * std::sin(a);
        } else if (p.sel.part == BODY_ELLIPSE) box->getGripPosition(p.sel.bShape->parent, CENTER_POINT_ELLIPSE, gx, gy);
        else box->getGripPosition(p.sel.bShape->parent, p.sel.part, gx, gy);
        handleShiftX = (float)gx - wx; handleShiftY = (float)gy - wy;
        inputHandler->beginSelectedDrag(p.sel, wx + handleShiftX, wy + handleShiftY, zoomLevel);
        pendingRemoveIntersections = p.sel.bShape->parent;
        return;
    }
    if (!inputHandler->fromHandle || !inputHandler->activeSelection.bShape) return;
    inputHandler->handleMove(action, wx + handleShiftX, wy + handleShiftY, zoomLevel, nextUpdate, multiDragPending, multiDragDX, multiDragDY);
    if (action != ACTION_UP) return;
    pendingRecalcIntersections = inputHandler->lastMovedShape;
    inputHandler->lastMovedShape = nullptr;
    inputHandler->fromHandle = false;
}

bool GLESRenderer::getSelectionBox(double out[5]) const {
    if (currentMode != SELECT || pickAiming || !inputHandler || screenWidth <= 0.f || viewWidth <= 0.f) return false;
    const SelectedPart p = ShapeRepository::selectedPart(box);
    if (p.count == 0) return false;
    SceneBounds b;
    if (p.grip) {
        b.valid = box->getGripPosition(p.sel.bShape->parent, p.sel.part, b.minX, b.minY);
        b.maxX = b.minX; b.maxY = b.minY;
    } else {
        std::vector<Shape*> chosen;
        for (auto* s : box->shapes) if (s->isSelected()) chosen.push_back(s);
        b = Geometry::shapesBounds(chosen);
    }
    double v[5];
    if (!b.valid || !getRulerView(v)) return false;
    out[0] = (p.derived ? 0 : 1) | (p.grip ? 0 : 2) |
             (inputHandler->activeSelection.bShape && inputHandler->downMoved && !inputHandler->fromHandle ? 4 : 0);
    out[1] = v[1] + b.minX * v[0]; out[2] = v[2] - b.maxY * v[0];
    out[3] = v[1] + b.maxX * v[0]; out[4] = v[2] - b.minY * v[0];
    return true;
}

bool GLESRenderer::isTouchOnEmptyCanvas() const {
    return currentMode == SELECT && inputHandler && inputHandler->panning();
}

bool GLESRenderer::isDraggingGrip() const {
    if (currentMode != SELECT || !inputHandler || inputHandler->draggingMany() || !inputHandler->activeSelection.bShape) return false;
    switch (inputHandler->activeSelection.part) {
        case BODY_LINE: case BODY_ARC: case BODY_RING: case BODY_ELLIPSE: case NONE: return false;
        default: return true;
    }
}

void GLESRenderer::cancelActiveGesture() {
    SceneLock lock(sceneMutex());
    drawingManager->cancelDraw();
    inputHandler->cancel();
    nextUpdate.active = false;
    pickAiming = false;
}

bool GLESRenderer::isIdleForRecording() const {
    // Yarım seçim adımları (setMode'un bıraktığı liste) ve ertelenmiş işlemler (onSceneReplaced'ın bıraktığı liste).
    const void* ptrs[] = {
        intersectionShape1, intersectionShape2, coincidentFirstShape, pairFirstShape, dimFirstShape, angleFirstShape,
        filletFirstShape, chamferFirstShape, mirrorFirstShape, symFirstShape, symSecondShape, arrayFirstShape,
        rotateFirstShape, scaleFirstShape,
        pendingRemoveIntersections, pendingRecalcIntersections, pendingIntersectionA, pendingIntersectionB,
        pendingCoincidentMaster, pendingCoincidentSlave, pendingGeometricShape, pendingPairA, pendingPairB,
        pendingDimensionShape, pendingSymA, pendingSymB, pendingSymAxisLine, pendingFixedPointShape, pendingDimPairA,
        pendingDimPairB, pendingAngleA, pendingAngleB, pendingPointOnOwner, pendingPointOnTarget, pendingFilletA,
        pendingFilletB, pendingChamferA, pendingChamferB, pendingOffsetShape, pendingMirrorShape, pendingMirrorAxisLine,
        pendingArrayShape, pendingRotateShape, pendingScaleShape,
        dimensionApplyShapeA, dimensionApplyShapeB, fixedPointApplyShape, filletApplyA, filletApplyB, chamferApplyA,
        chamferApplyB, offsetApplyShape, arrayApplyShape, rotateApplyShape, scaleApplyShape,
        nextUpdate.active ? (const void*)this : nullptr,
        inputHandler ? (const void*)inputHandler->activeSelection.bShape : nullptr,
        inputHandler ? (const void*)inputHandler->lastMovedShape : nullptr,
    };
    for (const void* p : ptrs) if (p) return false;
    if (coincidentFirstIsAxis || pendingDimPairBRef != CMC_GRIP || pendingAngleAxisRef != CMC_GRIP ||
        pendingSymAxisRef != CMC_GRIP || pendingMirrorAxisRef != CMC_GRIP || pendingCoincidentCategory != CMC_GRIP)
        return false;
    if (dimensionAwaitingValue || dimensionValueReady || fixedPointAwaitingValue || fixedPointValueReady ||
        dimensionApplyIsFillet || dimensionApplyIsChamfer || dimensionApplyIsChamferEdgeDim || dimensionApplyIsOffset ||
        dimensionApplyIsArray || dimensionApplyIsRotate || dimensionApplyIsScale)
        return false;
    if (pendingDeleteGeomIndex >= 0 || pendingDeleteCoincidentIndex >= 0 || draggingDimensionIndex >= 0 ||
        boxSelectActive || pickAiming || multiDragPending || axisXSelected || axisYSelected || originSelected)
        return false;
    if (!pendingTrimQueue.empty() || !pendingExtendQueue.empty()) return false;   // sahne kilidi altında (yazan da onu tutar)
    // inputHandler->pickCycleValid (üst üste uç döngüsü) engel DEĞİL: parça başlığına yazılır (SessionRecorder DPC).
    if (inputHandler && inputHandler->multiDragActive) return false;
    if (drawingManager && !drawingManager->idleForRecording()) return false;
    return true;
}

void GLESRenderer::deselectAll() {
    SceneLock lock(sceneMutex());
    if (box) box->clearAllSelections();
    axisXSelected  = false;
    axisYSelected  = false;
    originSelected = false;
}

void GLESRenderer::handleZoom(float focalX, float focalY, float scaleFactor) {
    SceneLock lock(sceneMutex());   // zoomLevel/cameraPos'u render okuyor
    // İki parmakla yakınlaştırma/uzaklaştırma artık moddan bağımsız, her zaman aktif
    inputHandler->handleZoom(focalX, focalY, scaleFactor,
                             screenWidth, screenHeight,
                             viewWidth, viewHeight,
                             zoomLevel, cameraPos,
                             [this]() { updateViewMatrix(); });
}

void GLESRenderer::setMode(int mode, bool clearSelections) {
    SceneLock lock(sceneMutex());   // render() bu işaretçileri GL thread'inde tüketiyor
    // Parmak modunda yarım şekil dokunuşlar arasında durur: çizimden çıkınca bırakılır.
    if (mode != DRAW && currentMode == DRAW && drawingManager->placedPoints() > 0) drawingManager->abandonShape();
    currentMode = static_cast<DrawMode>(mode);
    pickAiming = false;
    if (currentMode != DRAW) drawingManager->forgetDrawn();
    constraint_view::deleting = currentMode == DELETE_CONSTRAINT;
    if (box && clearSelections) box->clearAllSelections();
    intersectionShape1 = nullptr;
    intersectionShape2 = nullptr;
    coincidentFirstShape  = nullptr;
    coincidentFirstType   = NONE;
    coincidentFirstIsAxis = false;
    pairFirstShape = nullptr;
    axisXSelected  = false;
    axisYSelected  = false;
    originSelected = false;
    dimFirstShape  = nullptr;
    dimFirstType   = NONE;
    // Mod değişince yarım kalan bir dialog İSTEĞİ asılı kalmamalı — ama kullanıcının
    // ZATEN ONAYLADIĞI ("Uygula"ya bastığı) bir değer silinmemeli.
    //
    // NEDEN (2026-09-01, kullanıcı bildirdi: *"ölçü vermeye çalıştım, hiçbir şey olmadı,
    // hata da almıyorum"*): `applyDimensionValue` değeri yalnızca SAHNELER
    // (`dimensionValueReady = true`); kısıtlama bir sonraki karede, GL thread'inde
    // `render()` içinde kuruluyor. Aynı gün eklenen "ölçü uygulandıktan sonra SELECT'e
    // dön" davranışı `setMode`'u ARADA çağırıyor ve buradaki koşulsuz sıfırlama
    // onaylanmış işlemi daha uygulanmadan SESSİZCE yok ediyordu — ne kısıtlama kuruluyor
    // ne de uyarı çıkıyordu.
    dimensionAwaitingValue = false;
    if (!dimensionValueReady) {
        dimensionApplyShapeA   = nullptr;
        dimensionApplyGripA    = NONE;
        dimensionApplyShapeB   = nullptr;
        dimensionApplyGripB    = NONE;
    }
    pendingFixedPointShape  = nullptr;
    fixedPointAwaitingValue = false;
    fixedPointIsDraft       = false;
    if (!fixedPointValueReady) {
        fixedPointApplyShape    = nullptr;
        fixedPointApplyGrip     = NONE;
    }
    // YARIM KALAN çok adımlı seçimler de bırakılmalı. Buradaki listeye Çakışıklık /
    // İkili / Ölçü / Sabit Nokta baştan yazılmıştı ama ötekiler UNUTULMUŞTU: mod
    // değiştirince bu Shape*'ler AYAKTA kalıyordu ve moda geri dönünce ilk dokunuş
    // onları İKİNCİ adım sanıp kullanıyordu. Aradaki şekil silinmişse bu SARKAN bir
    // işaretçi olurdu (bu kod tabanında sarkan Shape* geçmişi var — bkz. render()'daki
    // pendingTrim bloğunun aynı gerekçeyle yaptığı toplu sıfırlama).
    // Ulaşılabilir bir yol: Nokta-Şekil-Üzerinde'de bir nokta seç → boş alana dokun
    // (mod SELECT'e düşer, seçim AYAKTA kalırdı) → o şekli sil → moda geri dön.
    angleFirstShape   = nullptr;
    filletFirstShape  = nullptr;
    chamferFirstShape = nullptr;
    mirrorFirstShape  = nullptr;
    symFirstShape  = nullptr; symFirstGrip  = NONE;
    symSecondShape = nullptr; symSecondGrip = NONE;
    arrayFirstShape  = nullptr;
    rotateFirstShape = nullptr;
    scaleFirstShape  = nullptr;
}

void GLESRenderer::onSceneReplaced() {
    SceneLock lock(sceneMutex());
    // Seçim ADIMLARI (ilk dokunuşlar): setMode'un zaten bıraktığı liste. Seçimi
    // TEMİZLEMEZ — Geri Al sonrası şekillerin seçili durumu kayıttan gelir.
    setMode(currentMode, /*clearSelections=*/false);
    coincidentFirstAxisCat = CMC_GRIP;

    // setMode'un KASITLI olarak koruduğu "onaylanmış değer" seçimleri de burada
    // gider: değeri onaylanmış olsa bile hedef şekil artık yok.
    dimensionValueReady  = false;
    dimensionApplyShapeA = nullptr; dimensionApplyGripA = NONE;
    dimensionApplyShapeB = nullptr; dimensionApplyGripB = NONE;
    fixedPointValueReady = false;
    fixedPointApplyShape = nullptr; fixedPointApplyGrip = NONE;
    dimensionApplyIsFillet  = false; filletApplyA  = filletApplyB  = nullptr;
    dimensionApplyIsChamfer = false; chamferApplyA = chamferApplyB = nullptr;
    dimensionApplyIsChamferEdgeDim = false;
    dimensionApplyIsOffset  = false; offsetApplyShape = nullptr;
    dimensionApplyIsArray   = false; arrayApplyShape  = nullptr;
    dimensionApplyIsRotate  = false; rotateApplyShape = nullptr;
    dimensionApplyIsScale   = false; scaleApplyShape  = nullptr;

    // Dokunmadan GL thread'ine ertelenmiş, henüz tüketilmemiş işlemler.
    pendingRemoveIntersections = pendingRecalcIntersections = nullptr;
    pendingIntersectionA = pendingIntersectionB = nullptr;
    pendingCoincidentMaster = pendingCoincidentSlave = nullptr;
    pendingCoincidentCategory = CMC_GRIP;
    pendingGeometricShape = nullptr;
    pendingPairA = pendingPairB = nullptr;
    pendingDimensionShape = nullptr;
    pendingDimensionGrip = NONE;
    pendingSymA = pendingSymB = pendingSymAxisLine = nullptr;
    pendingSymGripA = pendingSymGripB = NONE;
    pendingSymAxisRef = CMC_GRIP;
    pendingFixedPointShape = nullptr;
    pendingDimPairA = pendingDimPairB = nullptr;
    pendingDimPairBRef = CMC_GRIP;
    pendingAngleA = pendingAngleB = nullptr;
    pendingAngleAxisRef = CMC_GRIP;
    { std::lock_guard<std::mutex> lk(pendingTrimMutex); pendingTrimQueue.clear(); }
    { std::lock_guard<std::mutex> lk(pendingExtendMutex); pendingExtendQueue.clear(); }
    pendingPointOnOwner = pendingPointOnTarget = nullptr;
    pendingFilletA = pendingFilletB = nullptr;
    pendingChamferA = pendingChamferB = nullptr;
    pendingOffsetShape = nullptr;
    pendingMirrorShape = pendingMirrorAxisLine = nullptr;
    pendingMirrorAxisRef = CMC_GRIP;
    pendingArrayShape = pendingRotateShape = pendingScaleShape = nullptr;
    // İndeksler de bayatladı: Geri Al sonrası AYNI indeks başka bir kısıtlamadır.
    pendingDeleteGeomIndex = pendingDeleteCoincidentIndex = -1;
    draggingDimensionIndex = -1;
    boxSelectActive = false;

    // Süren sürükleme / çoklu taşıma ve çizim araçlarının kendi işaretçileri.
    nextUpdate.active = false;
    nextUpdate.shape  = nullptr;
    multiDragPending  = false;
    inputHandler->cancel();
    inputHandler->lastMovedShape = nullptr;
    drawingManager->onSceneReplaced();
}

void GLESRenderer::setDrawShape(DrawShape shape) {
    SceneLock lock(sceneMutex());
    drawingManager->setDrawShape(shape);
}

void GLESRenderer::setPolygonSides(int sides) {
    SceneLock lock(sceneMutex());
    drawingManager->setPolygonSides(sides);
}

std::string GLESRenderer::consumeConstraintWarning() {
    SceneLock lock(sceneMutex());
    std::string w = box->consumeConstraintWarning();
    std::string info; info.swap(box->pendingPickInfo);
    return w.empty() ? info : w;   // uyarı önceliklidir; seçim bilgisi yalnız uyarı yoksa
}

bool GLESRenderer::hasPendingDimensionRequest() {
    SceneLock lock(sceneMutex());
    return dimensionAwaitingValue;
}

double GLESRenderer::getPendingDimensionDefaultValue() {
    SceneLock lock(sceneMutex());
    return dimensionDefaultValue;
}

std::string GLESRenderer::getPendingDimensionTitle() {
    SceneLock lock(sceneMutex());
    if (dimensionApplyIsFillet)  return TR("Yuvarlatma yarıçapı", "Fillet radius");
    if (dimensionApplyIsChamfer) return TR("Pah mesafesi", "Chamfer distance");
    if (dimensionApplyIsOffset)  return TR("Öteleme mesafesi", "Offset distance");
    if (dimensionApplyIsArray) {
        const int parts = ArrayTool::profilePartCount(box, arrayApplyShape);
        if (parts > 1) return std::string(TR("Dizi: toplam adet (", "Array: total count (")) + std::to_string(parts) + TR(" parçalı profil)", "-part profile)");
        return TR("Dizi: toplam adet", "Array: total count");
    }
    if (dimensionApplyIsRotate) {
        const int parts = ArrayTool::profilePartCount(box, rotateApplyShape);
        if (parts > 1) return std::string(TR("Döndür (", "Rotate (")) + std::to_string(parts) + TR(" parçalı profil)", "-part profile)");
        return TR("Döndür", "Rotate");
    }
    if (dimensionApplyIsScale)   return TR("Ölçek katsayısı", "Scale factor");
    switch (dimensionApplyType) {
        case GC_LENGTH:          return dimensionApplyIsChamferEdgeDim ? TR("Pah mesafesi", "Chamfer distance") : TR("Uzunluk", "Length");
        case GC_RADIUS:
            if (dimensionApplyGripA == RX_POINT) return TR("Elips yatay yarı ekseni (Rx)", "Ellipse horizontal semi-axis (Rx)");
            if (dimensionApplyGripA == RY_POINT) return TR("Elips dikey yarı ekseni (Ry)", "Ellipse vertical semi-axis (Ry)");
            return TR("Yarıçap", "Radius");
        case GC_ANGLE:           return TR("Açı (°)", "Angle (°)");
        case GC_DISTANCE_H:      return TR("Yatay mesafe", "Horizontal distance");
        case GC_DISTANCE_V:      return TR("Dikey mesafe", "Vertical distance");
        case GC_DISTANCE_DIRECT: return TR("Mesafe", "Distance");
        default:                 return TR("Değer", "Value");
    }
}

bool GLESRenderer::isPendingScaleRequest() {
    SceneLock lock(sceneMutex());
    return dimensionAwaitingValue && dimensionApplyIsScale;
}

bool GLESRenderer::isPendingRotateRequest() {
    SceneLock lock(sceneMutex());
    return dimensionAwaitingValue && dimensionApplyIsRotate;
}

// Tam turda açı alanı yok sayılır; applyDimensionValue "değer > 0" beklediği için
// anlamlı bir değer (adım) geçirilir, gerçek adım uygulamada double'da hesaplanır.
void GLESRenderer::applyRotateValue(double angleDeg, int count, bool fullCircle) {
    {
        SceneLock lock(sceneMutex());
        rotateApplyCount = count;
        rotateApplyFullCircle = fullCircle;
    }
    applyDimensionValue(fullCircle ? 360.0 / (double)std::max(count, 1) : angleDeg);
}

void GLESRenderer::applyScaleValue(double value, bool copy) {
    {
        SceneLock lock(sceneMutex());
        scaleApplyCopy = copy;
    }
    applyDimensionValue(value);
}

// Değer dialogu açıkken NEYİN değiştirileceği görünsün: ölçünün/aracın şekilleri
// vurgulanır, dialog kapanınca vurgu kalkar (2026-11-06, kullanıcı isteği — iki "3"
// ölçüsünden hangisinin düzenlendiği anlaşılamıyordu). Yerinde ölçeklemede BÜTÜN profil.
void GLESRenderer::updateDialogHighlight() {
    if (!box) return;
    if (dimensionAwaitingValue && !dialogHighlightActive) {
        box->clearAllSelections();
        for (Shape* s : {dimensionApplyShapeA, dimensionApplyShapeB, filletApplyA, filletApplyB,
                         chamferApplyA, chamferApplyB, offsetApplyShape, arrayApplyShape,
                         rotateApplyShape}) {
            if (s) ShapeRepository::selectWholeShape(s);
        }
        // Dizi/Döndür kapalı profilin ya da bağlı açık zincirin tamamını çoğaltır: vurgu da öyle.
        for (Shape* s : {dimensionApplyIsArray ? arrayApplyShape : nullptr,
                         dimensionApplyIsRotate ? rotateApplyShape : nullptr}) {
            std::vector<ArrayTool::ProfilePart> parts;
            bool closed = false;
            if (s) ArrayTool::profileParts(box, s, parts, closed);
            for (const auto& p : parts) ShapeRepository::selectWholeShape(p.shape);
        }
        if (dimensionApplyIsScale && scaleApplyShape) {
            std::vector<Shape*> sub;
            ConstraintSolver::collectSubgraph(box, scaleApplyShape, sub);
            ShapeRepository::selectWholeShape(scaleApplyShape);
            for (Shape* s : sub) ShapeRepository::selectWholeShape(s);
        }
        dialogHighlightActive = true;
    } else if (!dimensionAwaitingValue && dialogHighlightActive) {
        box->clearAllSelections();
        dialogHighlightActive = false;
    }
}

void GLESRenderer::applyDimensionValue(double value) {
    SceneLock lock(sceneMutex());
    if (!dimensionAwaitingValue) return;
    dimensionValueToApply  = value;
    dimensionValueReady    = true;
    dimensionAwaitingValue = false;
}

void GLESRenderer::cancelDimensionRequest() {
    SceneLock lock(sceneMutex());
    dimensionAwaitingValue = false;
    dimensionApplyIsFillet = false;   // dialog iptal edilirse yuvarlatma da düşer
    filletApplyA           = nullptr;
    filletApplyB           = nullptr;
    dimensionApplyIsChamfer = false;  // dialog iptal edilirse pah da düşer
    chamferApplyA           = nullptr;
    chamferApplyB           = nullptr;
    dimensionApplyIsOffset  = false;  // dialog iptal edilirse öteleme de düşer
    offsetApplyShape        = nullptr;
    dimensionApplyIsArray   = false;  // dialog iptal edilirse dizi de düşer
    arrayApplyShape         = nullptr;
    dimensionApplyIsRotate  = false;  // dialog iptal edilirse döndürme de düşer
    rotateApplyShape        = nullptr;
    dimensionApplyIsScale   = false;  // dialog iptal edilirse ölçekleme de düşer
    scaleApplyShape         = nullptr;
    dimensionApplyShapeA   = nullptr;
    dimensionApplyGripA    = NONE;
    dimensionApplyShapeB   = nullptr;
    dimensionApplyGripB    = NONE;
}

bool GLESRenderer::hasPendingFixedPointRequest() {
    SceneLock lock(sceneMutex());
    return fixedPointAwaitingValue;
}

double GLESRenderer::getPendingFixedPointDefaultX() {
    SceneLock lock(sceneMutex());
    return fixedPointDefaultX;
}

double GLESRenderer::getPendingFixedPointDefaultY() {
    SceneLock lock(sceneMutex());
    return fixedPointDefaultY;
}

std::string GLESRenderer::getPendingFixedPointLabel() {
    SceneLock lock(sceneMutex());
    if (fixedPointAwaitingValue && fixedPointIsDraft)
        return drawingManager->firstPointIsCenter() ? TR("dairenin merkezi", "circle center") : TR("ilk nokta", "first point");
    if (!fixedPointAwaitingValue || !fixedPointApplyShape) return "";
    return ConstraintList::gripLabel(box, fixedPointApplyShape, (int)fixedPointApplyGrip);
}

void GLESRenderer::applyFixedPointValue(double x, double y) {
    SceneLock lock(sceneMutex());
    if (!fixedPointAwaitingValue) return;
    if (fixedPointIsDraft) {
        fixedPointIsDraft = fixedPointAwaitingValue = false;
        drawingManager->fixFirstPoint(x, y);
        return;
    }
    fixedPointXToApply     = x;
    fixedPointYToApply     = y;
    fixedPointValueReady   = true;
    fixedPointAwaitingValue = false;
}

void GLESRenderer::cancelFixedPointRequest() {
    SceneLock lock(sceneMutex());
    fixedPointAwaitingValue = false;
    fixedPointIsDraft       = false;
    fixedPointApplyShape    = nullptr;
    fixedPointApplyGrip     = NONE;
}

int GLESRenderer::hitTestDimensionAt(float screenX, float screenY) {
    SceneLock lock(sceneMutex());
    if (!box) return -1;
    float worldX, worldY;
    screenToWorld(screenX, screenY, worldX, worldY);

    // Silme modundaki ikon toleransından (8px) biraz daha cömert — parmakla basılı
    // tutup sürüklemeye elverişli olsun.
    float tol = 10.0f / zoomLevel;
    float bestD2 = tol * tol;
    int best = -1;
    for (int i = (int)box->geometricConstraints.size() - 1; i >= 0; --i) {
        const auto& gc = box->geometricConstraints[i];
        if (gc.type != GC_LENGTH && gc.type != GC_RADIUS && gc.type != GC_ANGLE &&
            gc.type != GC_DISTANCE_H && gc.type != GC_DISTANCE_V && gc.type != GC_DISTANCE_DIRECT)
            continue;
        // Pahın kendi açısı ÇİZİLMİYOR (bkz. ConstraintRenderer) — hit-test edilirse
        // ekranda görünmeyen bir hedef olurdu; kullanıcı pahın etiketini sürüklerken
        // ya da düzenlerken yanlışlıkla onu yakalardı.
        if (ConstraintHitTester::isChamferOwnAngle(gc)) continue;
        // AYNI GEREKÇE: Kısıtlama Listesi'nden gizlenmiş bir ölçü de görünmüyor,
        // dolayısıyla sürüklenebilir/düzenlenebilir bir hedef OLMAMALI.
        if (constraint_view::isHidden(gc)) continue;
        // Kullanıcının GÖRDÜĞÜ yere bak: değer METNİNİN kutusu (içindeyse uzaklık 0).
        // Eskiden ölçü çizgisinin ORTASINA bakılıyordu; otomatik yerleşim etiketi
        // çizgiden uzaklaştırdığında ve küçük bir detayda iki ölçünün orta noktası iç
        // içe olduğunda yazının üstüne dokunmak ÖTEKİ ölçüyü açıyordu (2026-11-06,
        // V-blok: "1.5"e dokunmak kanal genişliği "3"ü açtı).
        float d2;
        DimensionLabelLayout::Box lb;
        if (DimensionLabelLayout::labelBox(box, gc, zoomLevel, lb)) {
            const float cx = std::clamp(worldX, lb.minX, lb.maxX), cy = std::clamp(worldY, lb.minY, lb.maxY);
            d2 = (cx - worldX) * (cx - worldX) + (cy - worldY) * (cy - worldY);
        } else {
            float ax, ay;
            if (!constraintIconAnchor(gc, 0, ax, ay)) continue;
            d2 = (ax - worldX) * (ax - worldX) + (ay - worldY) * (ay - worldY);
        }
        if (d2 < bestD2) { bestD2 = d2; best = i; }
    }
    // Etiketin payına düşen dokunuşu daha yakındaki grip YA DA gövde alır (bkz. shapeBeatsLabel).
    if (best >= 0 && ConstraintHitTester::shapeBeatsLabel(box, worldX, worldY, bestD2,
                                                          5.0f / zoomLevel))   // seçim toleransı (bkz. InputHandler::selectTolerance)
        return -1;
    return best;
}

void GLESRenderer::beginDimensionDrag(int gcIndex) {
    SceneLock lock(sceneMutex());
    if (!box || gcIndex < 0 || gcIndex >= (int)box->geometricConstraints.size()) return;
    draggingDimensionIndex = gcIndex;
}

void GLESRenderer::updateDimensionDrag(float screenX, float screenY) {
    SceneLock lock(sceneMutex());
    if (!box || draggingDimensionIndex < 0 || draggingDimensionIndex >= (int)box->geometricConstraints.size())
        return;
    auto& gc = box->geometricConstraints[draggingDimensionIndex];
    float worldX, worldY;
    screenToWorld(screenX, screenY, worldX, worldY);

    if (gc.type == GC_LENGTH) {
        auto* line = dynamic_cast<Line*>(gc.shape);
        if (!line) return;
        float ldx = line->x2 - line->x1, ldy = line->y2 - line->y1;
        float llen = std::sqrt(ldx * ldx + ldy * ldy);
        if (llen < 1e-6f) return;
        float onx = -ldy / llen, ony = ldx / llen;
        float midX = (line->x1 + line->x2) * 0.5f, midY = (line->y1 + line->y2) * 0.5f;
        // İşaretli izdüşüm: parmak çizginin hangi tarafındaysa etiket o tarafa gider.
        gc.labelOffset = (worldX - midX) * onx + (worldY - midY) * ony;
        gc.labelOffsetCustom = true;
    } else if (gc.type == GC_RADIUS) {
        float cx, cy, r;
        if (auto* el = dynamic_cast<Ellipse*>(gc.shape)) { cx = el->cx; cy = el->cy; }
        else if (!ConstraintHitTester::constraintCircleOf(gc.shape, cx, cy, r)) return;
        gc.labelOffset = std::atan2(worldY - cy, worldX - cx);
        gc.labelOffsetCustom = true;
    } else if (gc.type == GC_ANGLE) {
        // Yay HER ZAMAN iki çizginin gerçek yönleri arasında kalır (gerçek bir CAD
        // programındaki gibi) — sürükleme yalnızca köşeden UZAKLIĞI (yarıçapı) değiştirir,
        // açısal konumu DEĞİL. Çizgiler yarıçapa yetişmiyorsa render katmanı (bkz.
        // ConstraintRenderer.cpp) uzantı çizgisi ekler; bu yüzden burada başka bir şey
        // gerekmiyor (2026-08-24: bir önceki tur "yay da dönsün" yaklaşımını denedi,
        // kullanıcı gerçek CAD davranışını istediğini netleştirdi — geri alındı).
        float vx, vy, fromRad, sweepRad;
        if (!ConstraintHitTester::constraintAngleWedge(gc, vx, vy, fromRad, sweepRad)) return;
        float dx = worldX - vx, dy = worldY - vy;
        float dist = std::sqrt(dx * dx + dy * dy);
        gc.labelOffset = std::max(dist, 2.0f / zoomLevel); // sıfıra/negatife çökmesin
        gc.labelOffsetCustom = true;
    } else if (gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V ||
               gc.type == GC_DISTANCE_DIRECT) {
        // ESKİDEN BURASI BOŞTU ("v1 kapsam dışı") — yani MESAFE ölçülerinin etiketi hiç
        // taşınamıyordu. Kullanıcı bunu cihazda bildirdi (2026-09-01): *"bir ölçü
        // verdiğimde ölçü etiketi ... başka bir şeklin üzerine denk geliyorsa o ölçünün
        // üzerine uzun basarak onu taşıyamıyorum"* — ve doğrulaması: *"select modunda
        // seçip sürükleyemiyorum zaten."* Belirtinin "eksenin/şeklin üzerindeyken"
        // görünmesi bir YANILTMAYDI: ölçü ÜST ÜSTE BİNMESİ ile ilgisi yok, mesafe
        // ölçüleri HİÇBİR yerde taşınamıyordu; kullanıcı çakışmayan durumlarda büyük
        // olasılıkla Uzunluk/Yarıçap/Açı ölçülerini taşıyor ve onlar çalışıyordu.
        //
        // Ofsetin anlamı ölçü tipine göre değişir (bkz. constraintDimensionSegment):
        //   H      → ölçü çizgisinin Y'si (yatay çizgi yukarı/aşağı kayar)
        //   V      → ölçü çizgisinin X'i (dikey çizgi sağa/sola kayar)
        //   DIRECT → iki noktaya DİK işaretli ofset (GC_LENGTH ile aynı kural)
        float ax, ay, bx, by;
        if (!ConstraintHitTester::constraintDistanceEndpoints(gc, ax, ay, bx, by)) return;
        if (gc.type == GC_DISTANCE_H) {
            gc.labelOffset = worldY - (ay + by) * 0.5f;
        } else if (gc.type == GC_DISTANCE_V) {
            gc.labelOffset = worldX - (ax + bx) * 0.5f;
        } else {
            float dx = bx - ax, dy = by - ay;
            float len = std::sqrt(dx * dx + dy * dy);
            if (len < 1e-6f) return;
            float nx = -dy / len, ny = dx / len;
            float midX = (ax + bx) * 0.5f, midY = (ay + by) * 0.5f;
            gc.labelOffset = (worldX - midX) * nx + (worldY - midY) * ny;
        }
        gc.labelOffsetCustom = true;
    }
}

void GLESRenderer::endDimensionDrag() {
    SceneLock lock(sceneMutex());
    if (draggingDimensionIndex >= 0 && box) box->pushState();
    draggingDimensionIndex = -1;
}

void GLESRenderer::beginDimensionEdit(int gcIndex) {
    SceneLock lock(sceneMutex());
    if (!box || gcIndex < 0 || gcIndex >= (int)box->geometricConstraints.size()) return;
    const auto& gc = box->geometricConstraints[gcIndex];
    dimensionApplyType     = gc.type;
    dimensionApplyShapeA   = gc.shape;
    dimensionApplyGripA    = gc.gripA;
    dimensionApplyShapeB   = gc.shapeB;
    dimensionApplyGripB    = gc.gripB;
    dimensionApplyAxisRef  = gc.axisRef;
    dimensionApplyIsFillet = false;
    dimensionApplyIsChamfer = false;
    dimensionApplyIsChamferEdgeDim = false;
    dimensionApplyIsOffset = false;
    dimensionApplyIsArray = false;
    dimensionApplyIsRotate = false;
    dimensionApplyIsScale = false;
    // GC_ANGLE için gc.value çözücünün HAM CCW değeri olabilir (300° gibi bir
    // reflex değer — bkz. AngleConstraint.cpp pickLeastMotionValue); dialogda
    // kullanıcının GÖRDÜĞÜ/beklediği kısa açıyı (60°) göstermek için
    // angleDisplayValueDeg kullanılır (2026-08-24: "60 yazdım ama 300 görünüyor").
    dimensionDefaultValue  = (gc.type == GC_ANGLE) ? ConstraintHitTester::angleDisplayValueDeg(gc) : gc.value;
    // PAH: saklanan değer kenarın BOYU, kullanıcının gördüğü/gireceği ise KESME
    // MESAFESİ (bkz. CornerArtifacts::chamferDisplay). GC_ANGLE'daki
    // angleDisplayValueDeg ile aynı "gösterilen ≠ saklanan" deseni.
    dimensionApplyIsChamferEdgeDim = false;
    if (gc.type == GC_LENGTH) {
        double aDist = 0.0, phiDeg = 0.0;
        if (CornerArtifacts::chamferDisplay(box, gc.shape, aDist, phiDeg)) {
            dimensionDefaultValue = aDist;
            dimensionApplyIsChamferEdgeDim = true;
        }
    }
    dimensionAwaitingValue = true;
}

static int drawnSizeConstraint(ShapeBox* box, Shape* s) {
    const auto type = dynamic_cast<Line*>(s) ? GC_LENGTH : GC_RADIUS;
    for (int i = 0; i < (int)box->geometricConstraints.size(); ++i)
        if (box->geometricConstraints[i].type == type && box->geometricConstraints[i].shape == s) return i;
    return -1;
}

// Çizilmiş noktanın yeri elle yazılabilir mi: -1 başka bir şeye bağlı (uca / eksene / gövdeye yapıştı), 0 serbest, 1 yeri verilmiş.
static int drawnPointState(ShapeBox* box, Shape* point, ShapeType& grip) {
    std::vector<BasicShape*> pts, bodies;
    point->getSubShapes(pts, bodies);
    const auto& subs = pts.empty() ? bodies : pts;
    if (subs.empty() || !subs[0]) return -1;
    grip = subs[0]->shape_type;
    if (box->findGroupFor(point, grip) >= 0) return -1;
    int state = 0;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.shape != point && gc.shapeB != point) continue;
        if (gc.type != GC_FIXED_POINT) return -1;
        state = 1;
    }
    return state;
}

void GLESRenderer::getDrawnSizes(double* out) {
    SceneLock lock(sceneMutex());
    std::fill(out, out + 5, 0.0);
    if (currentMode == DRAW && drawingManager->firstPointPlaced()) {
        if (!drawingManager->firstPointFree()) return;
        const glm::dvec2 p = drawingManager->firstPoint();
        out[0] = 4.0; out[1] = p.x; out[3] = p.y;
        out[2] = out[4] = drawingManager->firstPointFixed() ? 1.0 : 0.0;
        return;
    }
    const auto& parts = drawingManager->drawnParts();
    if (!box || currentMode != DRAW || parts.empty() || parts.size() > 2) return;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (std::find(box->shapes.begin(), box->shapes.end(), parts[i]) == box->shapes.end()) { std::fill(out, out + 5, 0.0); return; }
        if (auto* point = dynamic_cast<Point*>(parts[i])) {
            ShapeType grip;
            const int state = drawnPointState(box, point, grip);
            if (state < 0) return;
            out[0] = 4.0; out[1] = point->x; out[3] = point->y; out[2] = out[4] = state;
            return;
        }
        if (auto* line = dynamic_cast<Line*>(parts[i])) out[1 + 2 * i] = std::hypot(line->x2 - line->x1, line->y2 - line->y1);
        else if (auto* ring = dynamic_cast<Ring*>(parts[i])) out[1 + 2 * i] = ring->radius;
        out[2 + 2 * i] = drawnSizeConstraint(box, parts[i]) >= 0 ? 1.0 : 0.0;
    }
    out[0] = parts.size() == 2 ? 3.0 : dynamic_cast<Ring*>(parts[0]) ? 2.0 : 1.0;
}

int GLESRenderer::drawnShapeIndex(int part) {
    SceneLock lock(sceneMutex());
    double sizes[5];
    getDrawnSizes(sizes);
    const auto& parts = drawingManager->drawnParts();
    if (sizes[0] < 1.0 || drawingManager->firstPointPlaced() || part < 0 || part >= (int)parts.size()) return -1;
    return (int)(std::find(box->shapes.begin(), box->shapes.end(), parts[(size_t)part]) - box->shapes.begin());
}

void GLESRenderer::beginSizeOf(int shapeIndex) {
    SceneLock lock(sceneMutex());
    if (!box || shapeIndex < 0 || shapeIndex >= (int)box->shapes.size() || dimensionAwaitingValue || dimensionValueReady) return;
    Shape* s = box->shapes[(size_t)shapeIndex];
    if (auto* point = dynamic_cast<Point*>(s)) {       // Sabit Nokta aracıyla aynı diyalog ve uygulama yolu
        ShapeType grip;
        if (drawnPointState(box, s, grip) < 0 || fixedPointAwaitingValue || fixedPointValueReady) return;
        fixedPointApplyShape = s; fixedPointApplyGrip = grip;
        fixedPointDefaultX = point->x; fixedPointDefaultY = point->y;
        fixedPointAwaitingValue = true;
        return;
    }
    const bool line = dynamic_cast<Line*>(s) != nullptr;
    if (!line && !dynamic_cast<Ring*>(s)) return;
    const int given = drawnSizeConstraint(box, s);
    if (given >= 0) { beginDimensionEdit(given); return; }
    pendingDimensionShape = s;       // diyalog isteğini render() kurar (Ölçüler araçlarıyla aynı yol)
    pendingDimensionType  = line ? GC_LENGTH : GC_RADIUS;
    pendingDimensionGrip  = NONE;
}

void GLESRenderer::beginFirstPoint() {
    SceneLock lock(sceneMutex());
    if (currentMode != DRAW || !drawingManager->firstPointFree() || fixedPointAwaitingValue || fixedPointValueReady) return;
    const glm::dvec2 p = drawingManager->firstPoint();
    fixedPointDefaultX = p.x; fixedPointDefaultY = p.y;
    fixedPointIsDraft = fixedPointAwaitingValue = true;
}

void GLESRenderer::render() {
    if (!isReady) return;

    // Kilit EN BAŞTA: processPendingUpdates çözücüyü koşturup şekilleri yazıyor.
    // Eskiden kilidin DIŞINDAYDI — dokunma thread'i aynı anda hit-test için şekil
    // listesini tarayıp nextUpdate'e yazabiliyordu (bkz. SceneLock.h).
    SceneLock lock(sceneMutex());

    if (needsReload || box->gpuDataDirty) {
        box->reloadGPU();
        needsReload = false;
        box->gpuDataDirty = false;
    }

    ModeDispatcher::processPendingUpdates(this);
    updateDialogHighlight();

    // ── Trim: dokunulan parçayı sil. Diğer TÜM ertelenmiş işlemlerden ÖNCE
    // çalışır çünkü şekil SİLER — sonraki bloklara sarkan (dangling) bir Shape*
    // kalmasın diye şekle işaret eden bekleyen tüm işaretçiler de sıfırlanır
    // (bu kod tabanında sarkan Shape* geçmişi var, bkz. CONTEXT.md clear() hatası).
    std::deque<std::pair<float, float>> trimBatch;
    { std::lock_guard<std::mutex> lk(pendingTrimMutex); trimBatch.swap(pendingTrimQueue); }
    for (const auto& tp : trimBatch) {
        // Önceki kırpma şekil silmiş / bölmüş olabilir: hedefi dokunuş koordinatından YENİDEN çöz.
        Shape* trimTarget = ModeDispatcher::resolveTrimTarget(this, tp.first, tp.second);
        if (!trimTarget) continue;
        if (box->trimAt(trimTarget, tp.first, tp.second)) {
            box->reloadGPU();
            inputHandler->cancel();          // activeSelection silinmiş şekli göstermesin
            pendingRemoveIntersections = nullptr;
            pendingRecalcIntersections = nullptr;
            pendingIntersectionA = nullptr;
            pendingIntersectionB = nullptr;
            { std::lock_guard<std::mutex> lk(pendingExtendMutex); pendingExtendQueue.clear(); }
            pendingPointOnOwner = nullptr;
            pendingPointOnTarget = nullptr;
            coincidentFirstShape = nullptr; coincidentFirstType = NONE;
            pendingFilletA = pendingFilletB = nullptr;
            filletApplyA = filletApplyB = nullptr;
            filletFirstShape = nullptr;
            pendingChamferA = pendingChamferB = nullptr;
            chamferApplyA = chamferApplyB = nullptr;
            chamferFirstShape = nullptr;
            pendingOffsetShape = nullptr;
            offsetApplyShape = nullptr;
            mirrorFirstShape = nullptr;
            pendingMirrorShape = nullptr;
            pendingMirrorAxisLine = nullptr;
            symFirstShape = nullptr;  symFirstGrip = NONE;
            symSecondShape = nullptr; symSecondGrip = NONE;
            pendingSymA = nullptr;    pendingSymB = nullptr;
            pendingSymAxisLine = nullptr;
            pendingSymAxisRef = CMC_GRIP;
            arrayFirstShape = nullptr;
            pendingArrayShape = nullptr;
            arrayApplyShape = nullptr;
            rotateFirstShape = nullptr;
            pendingRotateShape = nullptr;
            rotateApplyShape = nullptr;
            scaleFirstShape = nullptr;
            pendingScaleShape = nullptr;
            scaleApplyShape = nullptr;
        } else if (box->consumeSceneRestored()) {
            onSceneReplaced();   // kapı reddetti, sahne kayıttan geri yüklendi: işaretçiler yeni
            { std::lock_guard<std::mutex> lk(pendingExtendMutex); pendingExtendQueue.clear(); }
        }
    }

    // ── Uzat: Trim'in hemen ardından, kısıtlama listelerine dokunan diğer
    // bloklardan ÖNCE. Şekil silmediği için Trim'deki sarkan-pointer temizliği
    // gerekmiyor; yalnızca geometri değiştiği için GPU tazeleniyor.
    // KUYRUK (Kırp ile aynı gerekçe, 2026-11-18): koordinat kuyruğu, hedef işlem anında yeniden çözülür.
    {
        std::deque<std::pair<float, float>> extendBatch;
        { std::lock_guard<std::mutex> lk(pendingExtendMutex); extendBatch.swap(pendingExtendQueue); }
        for (const auto& ep : extendBatch) {
            Shape* extendTarget = ModeDispatcher::resolveExtendTarget(this, ep.first, ep.second);
            if (!extendTarget) continue;
            if (box->extendAt(extendTarget, ep.first, ep.second)) {
                box->reloadGPU();
                inputHandler->cancel();
            } else if (box->consumeSceneRestored()) {
                onSceneReplaced();   // kapı reddetti, sahne kayıttan geri yüklendi: işaretçiler yeni (kuyruk hedefi yeniden çözer)
            }
        }
    }

    // Yuvarlat: iki çizgi seçildi → yarıçap dialogu için hazırla. Varsayılan değer
    // sahne ölçeğine göre: kısa çizginin dörtte biri (çoğu köşede sığar).
    if (pendingFilletA && pendingFilletB) {
        auto lineLen = [](Shape* s) -> double {
            auto* l = dynamic_cast<Line*>(s);
            if (!l) return 0.0;
            double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
            return std::sqrt(dx * dx + dy * dy);
        };
        double defaultRadius = lastFilletRadius > 0.0
                ? lastFilletRadius
                : niceRoundDown(std::min(lineLen(pendingFilletA), lineLen(pendingFilletB)) * 0.25);

        filletApplyA  = pendingFilletA;
        filletApplyAX = pendingFilletAX; filletApplyAY = pendingFilletAY;
        filletApplyB  = pendingFilletB;
        filletApplyBX = pendingFilletBX; filletApplyBY = pendingFilletBY;
        dimensionApplyIsFillet = true;
        dimensionDefaultValue  = defaultRadius;
        dimensionAwaitingValue = true;
        pendingFilletA = pendingFilletB = nullptr;
    }

    // Pah: Yuvarlat ile aynı akış, varsayılan değer de aynı kuralla hesaplanıyor.
    if (pendingChamferA && pendingChamferB) {
        auto lineLen = [](Shape* s) -> double {
            auto* l = dynamic_cast<Line*>(s);
            if (!l) return 0.0;
            double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
            return std::sqrt(dx * dx + dy * dy);
        };
        double defaultDistance = lastChamferDistance > 0.0
                ? lastChamferDistance
                : niceRoundDown(std::min(lineLen(pendingChamferA), lineLen(pendingChamferB)) * 0.25);

        chamferApplyA  = pendingChamferA;
        chamferApplyAX = pendingChamferAX; chamferApplyAY = pendingChamferAY;
        chamferApplyB  = pendingChamferB;
        chamferApplyBX = pendingChamferBX; chamferApplyBY = pendingChamferBY;
        dimensionApplyIsChamfer = true;
        dimensionDefaultValue   = defaultDistance;
        dimensionAwaitingValue  = true;
        pendingChamferA = pendingChamferB = nullptr;
    }

    // Öteleme: tek şekil seçildi → varsayılan mesafeyi şeklin kendi ölçeğine göre hesapla.
    if (pendingOffsetShape) {
        double defaultDistance = 10.0;
        if (auto* l = dynamic_cast<Line*>(pendingOffsetShape)) {
            double dx = l->x2 - l->x1, dy = l->y2 - l->y1;
            defaultDistance = std::sqrt(dx * dx + dy * dy) * 0.1;
        } else if (auto* a = dynamic_cast<Arc*>(pendingOffsetShape)) {
            defaultDistance = a->getRadius() * 0.2;
        } else if (auto* rg = dynamic_cast<Ring*>(pendingOffsetShape)) {
            defaultDistance = rg->radius * 0.2;
        }
        if (defaultDistance < 1.0f) defaultDistance = 1.0f;

        offsetApplyShape = pendingOffsetShape;
        offsetApplyX = pendingOffsetX; offsetApplyY = pendingOffsetY;
        dimensionApplyIsOffset = true;
        dimensionDefaultValue  = defaultDistance;
        dimensionAwaitingValue = true;
        pendingOffsetShape = nullptr;
    }

    // Aynala: iki seçim de tamam → değer dialogu YOK, doğrudan uygula.
    // "Önce kopyala, yuvayı HEMEN boşalt, sonra işle" (2026-11-18): işlem sürerken gelen yeni dokunuş yuvaya yazılırsa
    // bitişte `= nullptr` onu silmesin (aynı yarış — bkz. Kırp kuyruğu).
    if (pendingMirrorShape && (pendingMirrorAxisLine || pendingMirrorAxisRef != CMC_GRIP)) {
        Shape* mShape = pendingMirrorShape; Shape* mAxis = pendingMirrorAxisLine; auto mRef = pendingMirrorAxisRef;
        pendingMirrorShape    = nullptr;
        pendingMirrorAxisLine = nullptr;
        pendingMirrorAxisRef  = CMC_GRIP;
        if (box->mirrorProfileAt(mShape, mAxis, mRef)) {
            box->reloadGPU();
            inputHandler->cancel();
        }
    }

    // Dizi: adım vektörü belirlendi → adet (örnek sayısı) dialogu için hazırla.
    if (pendingArrayShape) {
        arrayApplyShape = pendingArrayShape;
        arrayApplyDX = pendingArrayDX; arrayApplyDY = pendingArrayDY;
        dimensionApplyIsArray = true;
        dimensionDefaultValue = 3.0;
        dimensionAwaitingValue = true;
        pendingArrayShape = nullptr;
    }

    // Döndür: pivot belirlendi → açı (derece, CCW) dialogu için hazırla.
    if (pendingRotateShape) {
        rotateApplyShape = pendingRotateShape;
        rotateApplyPivotX = pendingRotatePivotX; rotateApplyPivotY = pendingRotatePivotY;
        dimensionApplyIsRotate = true;
        dimensionDefaultValue  = 90.0;
        dimensionAwaitingValue = true;
        pendingRotateShape = nullptr;
    }

    // Ölçekle: pivot belirlendi → katsayı dialogu için hazırla.
    if (pendingScaleShape) {
        scaleApplyShape = pendingScaleShape;
        scaleApplyPivotX = pendingScalePivotX; scaleApplyPivotY = pendingScalePivotY;
        dimensionApplyIsScale = true;
        dimensionDefaultValue = 2.0;
        dimensionAwaitingValue = true;
        pendingScaleShape = nullptr;
    }

    if (pendingPointOnOwner && pendingPointOnTarget) {
        Shape* poOwner = pendingPointOnOwner; Shape* poTarget = pendingPointOnTarget; auto poGrip = pendingPointOnGrip;
        pendingPointOnOwner  = nullptr;
        pendingPointOnTarget = nullptr;
        if (box->addPointOnShape(poOwner, poGrip, poTarget)) {
            box->reloadGPU();
            box->pushState();
        }
    }

    // ── Kısıtlama silme: bekleyen İNDEKS'ler bayatlamadan, kısıtlama listelerini
    // değiştirebilecek diğer tüm bloklardan ÖNCE tüketilir. Silmek serbestlik
    // derecesi EKLER (ihlal yaratamaz), bu yüzden yeniden çözmeye gerek yok —
    // yalnızca kaydı sil, GPU'yu tazele, geçmişe yaz.
    if (pendingDeleteGeomIndex >= 0 || pendingDeleteCoincidentIndex >= 0) {
        // handleDeleteConstraintMode ikisinden yalnızca BİRİNİ >= 0 bırakır
        bool removed = (pendingDeleteGeomIndex >= 0)
                       ? box->removeGeometricConstraintAt(pendingDeleteGeomIndex)
                       : box->removeCoincidentGroupAt(pendingDeleteCoincidentIndex);
        if (removed) {
            box->reloadGPU();
            box->pushState();
            LOGD("Kisitlama silindi.");
        }
        pendingDeleteGeomIndex = -1;
        pendingDeleteCoincidentIndex = -1;
    }

    // Dokunma thread'inden ertelenen GL işlemleri — burada GL context geçerli
    if (pendingRemoveIntersections) {
        // Yalnız NOKTALAR: çift kaydı bırakınca yapılacak tazeleme için kalmalı (bkz. IntersectionManager).
        box->clearIntersectionPointsOf(pendingRemoveIntersections);
        pendingRemoveIntersections = nullptr;
        box->reloadGPU();
    }
    if (pendingRecalcIntersections) {
        box->recalcIntersectionsOf(pendingRecalcIntersections);
        pendingRecalcIntersections = nullptr;
        box->reloadGPU();
    }
    if (pendingIntersectionA && pendingIntersectionB) {
        Shape* ixA = pendingIntersectionA; Shape* ixB = pendingIntersectionB;
        pendingIntersectionA = nullptr;
        pendingIntersectionB = nullptr;
        size_t before = box->shapes.size();
        box->addIntersection(ixA, ixB);
        if (box->shapes.size() > before) {
            box->reloadGPU();
            box->pushState();
            LOGD("Intersection: %zu nokta eklendi.", box->shapes.size() - before);
        } else {
            LOGD("Intersection: Kesisim bulunamadi.");
        }
        box->clearAllSelections();
    }
    if (pendingGeometricShape) {
        Shape* gShape = pendingGeometricShape; auto gType = pendingGeometricType;
        pendingGeometricShape = nullptr;
        bool added = (gType == GC_HORIZONTAL)
                     ? box->addHorizontal(gShape)
                     : box->addVertical(gShape);
        if (added) {
            box->reloadGPU();
            box->pushState();
        } else if (!box->hasPendingConstraintWarning()) {
            // Çözücü çelişkisi DIŞINDAKİ redler (geçersiz seçim/değer) hiçbir mesaj
            // bırakmıyordu: ekranda hiçbir şey değişmiyor, kullanıcı kısıtlamanın
            // eklendiğini sanıyordu (2026-08-21: "kabul ediliyor ama ölçü görünmüyor").
            box->reportConstraintConflict(TR("Bu kısıtlama bu şekle uygulanamıyor.", "This constraint cannot be applied to this shape."));
        }
    }
    if (pendingPairA && pendingPairB) {
        Shape* pA = pendingPairA; Shape* pB = pendingPairB; auto pType = pendingPairType;
        pendingPairA = nullptr;
        pendingPairB = nullptr;
        bool added = (pType == GC_PARALLEL)     ? box->addParallel(pA, pB)
                   : (pType == GC_EQUAL_LENGTH)  ? box->addEqualLength(pA, pB)
                   : (pType == GC_EQUAL_RADIUS)  ? box->addEqualRadius(pA, pB)
                   : (pType == GC_CONCENTRIC)    ? box->addConcentric(pA, pB)
                   :                                          box->addTangent(pA, pB);
        if (added) {
            box->reloadGPU();
            box->pushState();
        } else if (!box->hasPendingConstraintWarning()) {
            // Çözücü çelişkisi DIŞINDAKİ redler (geçersiz seçim/değer) hiçbir mesaj
            // bırakmıyordu: ekranda hiçbir şey değişmiyor, kullanıcı kısıtlamanın
            // eklendiğini sanıyordu (2026-08-21: "kabul ediliyor ama ölçü görünmüyor").
            box->reportConstraintConflict(TR("Bu kısıtlama bu şekil çiftine uygulanamıyor.", "This constraint cannot be applied to this pair of shapes."));
        }
    }
    // Simetri: iki grip + eksen hazır → kısıtlamayı kur (dialog yok).
    if (pendingSymA && pendingSymB && (pendingSymAxisLine || pendingSymAxisRef != CMC_GRIP)) {
        Shape* syA = pendingSymA; auto syGA = pendingSymGripA; Shape* syB = pendingSymB; auto syGB = pendingSymGripB;
        Shape* syAxis = pendingSymAxisLine; auto syRef = pendingSymAxisRef;
        pendingSymA = nullptr; pendingSymGripA = NONE;
        pendingSymB = nullptr; pendingSymGripB = NONE;
        pendingSymAxisLine = nullptr;
        pendingSymAxisRef  = CMC_GRIP;
        bool added = box->addSymmetric(syA, syGA, syB, syGB, syAxis, syRef);
        if (added) {
            box->reloadGPU();
            box->pushState();
        } else if (!box->hasPendingConstraintWarning()) {
            box->reportConstraintConflict(TR("Bu iki nokta bu eksene göre simetrik yapılamıyor.", "These two points cannot be made symmetric about this axis."));
        }
    }
    if (pendingCoincidentSlave) {
        Shape* cMaster = pendingCoincidentMaster; auto cMasterType = pendingCoincidentMasterType;
        Shape* cSlave = pendingCoincidentSlave;   auto cSlaveType = pendingCoincidentSlaveType;
        auto cCat = pendingCoincidentCategory;
        pendingCoincidentMaster   = nullptr;
        pendingCoincidentSlave    = nullptr;
        pendingCoincidentCategory = CMC_GRIP;
        if (cCat == CMC_GRIP && cMaster != nullptr) {
            box->addCoincident(cMaster, cMasterType, cSlave, cSlaveType);
        } else if (cCat != CMC_GRIP) {
            box->addCoincidentToAxis(cCat, cSlave, cSlaveType);
        }
        box->reloadGPU();
    }

    // ── Boyutsal kısıtlama: seçim tamamlandı → mevcut değeri hesapla, Kotlin
    // dialog'unu bekle (senkron DEĞİL — birkaç kare boyunca askıda kalabilir) ──
    if (pendingDimensionShape) {
        double defaultValue = 0.0;
        if (pendingDimensionType == GC_LENGTH) {
            if (auto* line = dynamic_cast<Line*>(pendingDimensionShape)) {
                double dx = line->x2 - line->x1, dy = line->y2 - line->y1;
                defaultValue = std::sqrt(dx * dx + dy * dy);
            }
        } else if (pendingDimensionType == GC_ANGLE) {
            // Arc'ın kendi açısı (start->end süpürme), derece cinsinden
            if (auto* arc = dynamic_cast<Arc*>(pendingDimensionShape))
                defaultValue = arc->body->getSweepAngle() * 180.0 / M_PI;
        } else { // GC_RADIUS
            if (auto* arc = dynamic_cast<Arc*>(pendingDimensionShape)) defaultValue = arc->getRadius();
            else if (auto* ring = dynamic_cast<Ring*>(pendingDimensionShape)) defaultValue = ring->radius;
            else if (auto* el = dynamic_cast<Ellipse*>(pendingDimensionShape))
                defaultValue = (pendingDimensionGrip == RX_POINT) ? el->rx : el->ry;
        }
        dimensionApplyType     = pendingDimensionType;
        dimensionApplyShapeA   = pendingDimensionShape;
        dimensionApplyGripA    = pendingDimensionGrip;
        dimensionApplyShapeB   = nullptr;
        dimensionApplyGripB    = NONE;
        dimensionApplyAxisRef  = CMC_GRIP; // Arc'ın kendi açısı için doğru sentinel
        dimensionDefaultValue  = defaultValue;
        dimensionAwaitingValue = true;
        pendingDimensionShape = nullptr;
        pendingDimensionGrip  = NONE;
    }
    if (pendingDimPairA && (pendingDimPairB || pendingDimPairBRef != CMC_GRIP)) {
        double ax, ay, bx = 0.0, by = 0.0; // B orijinse (0,0) zaten doğru varsayılan
        box->getGripPosition(pendingDimPairA, pendingDimPairAGrip, ax, ay);
        if (pendingDimPairB && pendingDimPairBGrip != NONE) box->getGripPosition(pendingDimPairB, pendingDimPairBGrip, bx, by);
        // Eksene mesafede referans nokta, A'nın o eksene dik izdüşümü — çözücüdeki
        // axisReference() ve çizimdeki refX/refY ile AYNI kural.
        else if (pendingDimPairBRef == CMC_AXIS_X) { bx = ax; by = 0.0; }
        else if (pendingDimPairBRef == CMC_AXIS_Y) { bx = 0.0; by = ay; }
        double defaultValue = 0.0;
        if (pendingDimPairType == GC_DISTANCE_H) {
            defaultValue = std::fabs(ax - bx);
        } else if (pendingDimPairType == GC_DISTANCE_V) {
            defaultValue = std::fabs(ay - by);
        } else if (pendingDimPairB && pendingDimPairBGrip == NONE) {
            // Noktadan çizgiye dik mesafe
            if (auto* line = dynamic_cast<Line*>(pendingDimPairB)) {
                double ldx = line->x2 - line->x1, ldy = line->y2 - line->y1;
                double ll = std::sqrt(ldx * ldx + ldy * ldy);
                if (ll > 1e-6) {
                    double nx = -ldy / ll, ny = ldx / ll;
                    defaultValue = std::fabs((ax - line->x1) * nx + (ay - line->y1) * ny);
                }
            }
        } else {
            // Noktadan noktaya (ya da noktadan orijine, bx=by=0) düz mesafe
            double dx = ax - bx, dy = ay - by;
            defaultValue = std::sqrt(dx * dx + dy * dy);
        }
        dimensionApplyType     = pendingDimPairType;
        dimensionApplyShapeA   = pendingDimPairA;
        dimensionApplyGripA    = pendingDimPairAGrip;
        dimensionApplyShapeB   = pendingDimPairB; // orijinse nullptr olarak kalır
        dimensionApplyGripB    = pendingDimPairBGrip;
        dimensionApplyAxisRef  = pendingDimPairBRef; // orijin/eksen referansı (şekle mesafede CMC_GRIP)
        dimensionDefaultValue  = defaultValue;
        dimensionAwaitingValue = true;
        pendingDimPairA = nullptr;
        pendingDimPairB = nullptr;
        pendingDimPairBRef = CMC_GRIP;
    }
    if (pendingAngleA && (pendingAngleB || pendingAngleAxisRef != CMC_GRIP)) {
        // Mevcut açıyı (sadece görüntüleme amaçlı) hesapla — çözücünün evalResiduals'taki
        // GC_ANGLE formülüyle AYNI referans/yön kuralı: Line-Line'da gc.shape (İLK seçilen)
        // 0° referans; Line-Eksen'de EKSEN 0° referans, Line hedefe döner. atan2 tabanlı,
        // [0°,360°) — saat yönünün tersine (CCW) ölçülür.
        auto* lineA = dynamic_cast<Line*>(pendingAngleA);
        auto* lineB = dynamic_cast<Line*>(pendingAngleB);
        double defaultValue = 0.0;
        if (lineA && (lineB || (!pendingAngleB && (pendingAngleAxisRef == CMC_AXIS_X || pendingAngleAxisRef == CMC_AXIS_Y)))) {
            // Uygulamayla aynı yan kuralı (V-blok 2026-11-06, eksen 2026-12-20) — bkz. AngleConstraint::proposedAngleDeg.
            defaultValue = AngleConstraint::proposedAngleDeg(box, lineA, lineB, pendingAngleAxisRef);
        } else if (lineA) {
            double ldx = lineA->x2 - lineA->x1, ldy = lineA->y2 - lineA->y1;
            double refX, refY, rotX, rotY;
            if (pendingAngleB) {
                refX = ldx; refY = ldy;
                if (auto* lineB = dynamic_cast<Line*>(pendingAngleB)) { rotX = lineB->x2 - lineB->x1; rotY = lineB->y2 - lineB->y1; }
                else { rotX = 1.0; rotY = 0.0; }
            } else if (pendingAngleAxisRef == CMC_AXIS_X) { refX = 1.0; refY = 0.0; rotX = ldx; rotY = ldy; }
            else { refX = 0.0; refY = 1.0; rotX = ldx; rotY = ldy; }
            double lref = std::sqrt(refX*refX+refY*refY), lrot = std::sqrt(rotX*rotX+rotY*rotY);
            if (lref > 1e-6 && lrot > 1e-6) {
                double cross = refX*rotY - refY*rotX;
                double dot   = refX*rotX + refY*rotY;
                defaultValue = std::atan2(cross, dot) * 180.0 / M_PI;
                if (defaultValue < 0.0) defaultValue += 360.0;
            }
        }
        dimensionApplyType     = GC_ANGLE;
        dimensionApplyShapeA   = pendingAngleA;
        dimensionApplyGripA    = NONE;
        dimensionApplyShapeB   = pendingAngleB; // eksene açıysa nullptr
        dimensionApplyGripB    = NONE;
        dimensionApplyAxisRef  = pendingAngleAxisRef;
        dimensionDefaultValue  = defaultValue;
        dimensionAwaitingValue = true;
        pendingAngleA = nullptr;
        pendingAngleB = nullptr;
        pendingAngleAxisRef = CMC_GRIP;
    }
    // ── Boyutsal kısıtlama: Kotlin'den değer geldi → gerçek addXXX çağrısı ──
    if (dimensionValueReady && dimensionApplyIsFillet) {
        // Yuvarlatma: bir kısıtlama eklemiyor, GEOMETRİ değiştiriyor (yay yaratıp
        // çizgileri kırpıyor/uzatıyor) — bu yüzden ayrı bir dal.
        if (box->filletAt(filletApplyA, filletApplyAX, filletApplyAY,
                          filletApplyB, filletApplyBX, filletApplyBY,
                          dimensionValueToApply)) {
            lastFilletRadius = dimensionValueToApply;
            box->reloadGPU();
            inputHandler->cancel();
        }
        dimensionValueReady    = false;
        dimensionApplyIsFillet = false;
        filletApplyA = filletApplyB = nullptr;
        if (box->consumeSceneRestored()) onSceneReplaced();   // tutarsız sonuç geri yüklendi: işaretçiler yeni
    } else if (dimensionValueReady && dimensionApplyIsChamfer) {
        // Pah: Yuvarlat ile aynı gerekçe — kısıtlama eklemiyor, geometri değiştiriyor.
        if (box->chamferAt(chamferApplyA, chamferApplyAX, chamferApplyAY,
                           chamferApplyB, chamferApplyBX, chamferApplyBY,
                           dimensionValueToApply)) {
            lastChamferDistance = dimensionValueToApply;
            box->reloadGPU();
            inputHandler->cancel();
        }
        dimensionValueReady     = false;
        dimensionApplyIsChamfer = false;
        chamferApplyA = chamferApplyB = nullptr;
        if (box->consumeSceneRestored()) onSceneReplaced();   // tutarsız sonuç geri yüklendi: işaretçiler yeni
    } else if (dimensionValueReady && dimensionApplyIsOffset) {
        // Öteleme: kısıtlama eklemiyor, bağımsız bir paralel kopya oluşturuyor.
        if (box->offsetAt(offsetApplyShape, offsetApplyX, offsetApplyY, dimensionValueToApply)) {
            box->reloadGPU();
            inputHandler->cancel();
        }
        dimensionValueReady    = false;
        dimensionApplyIsOffset = false;
        offsetApplyShape       = nullptr;
    } else if (dimensionValueReady && dimensionApplyIsArray) {
        // Dizi: kısıtlama eklemiyor, bağımsız kopyalar oluşturuyor. Değer "adet"
        // (toplam örnek sayısı) — en yakın tam sayıya yuvarlanıyor.
        // Önce double'da kırp: int'e sığmayan bir değerde lround/dönüşüm tanımsız
        // davranıştır; sınırın üstü ArrayTool'da anlaşılır bir mesajla reddedilir.
        double rawCount = std::isfinite(dimensionValueToApply) ? dimensionValueToApply : 0.0;
        rawCount = std::max(-1.0, std::min(rawCount, (double)ArrayTool::kMaxCount + 1.0));
        int count = (int)std::lround(rawCount);
        if (box->arrayAt(arrayApplyShape, arrayApplyDX, arrayApplyDY, count)) {
            box->reloadGPU();
            inputHandler->cancel();
        }
        dimensionValueReady   = false;
        dimensionApplyIsArray = false;
        arrayApplyShape       = nullptr;
    } else if (dimensionValueReady && dimensionApplyIsRotate) {
        // Döndür / dairesel dizi: count-1 kopya, orijinale kısıtlarla bağlı (2026-11-07).
        const int count = std::max(1, std::min(rotateApplyCount, RotateTool::kMaxCount + 1));
        const double step = rotateApplyFullCircle ? 360.0 / (double)count
                                                  : (double)dimensionValueToApply;
        rotateApplyCount = 2;
        rotateApplyFullCircle = false;
        if (box->rotateAt(rotateApplyShape, rotateApplyPivotX, rotateApplyPivotY, step, count)) {
            box->reloadGPU();
            inputHandler->cancel();
        }
        dimensionValueReady    = false;
        dimensionApplyIsRotate = false;
        rotateApplyShape       = nullptr;
    } else if (dimensionValueReady && dimensionApplyIsScale) {
        // Ölçekle: varsayılan YERİNDE (bağlı profil, ölçülerle birlikte — 2026-11-06,
        // kullanıcı kararı); dialogda "Kopya oluştur" işaretliyse eski bağımsız kopya.
        const bool ok = scaleApplyCopy
                ? box->scaleAt(scaleApplyShape, scaleApplyPivotX, scaleApplyPivotY, dimensionValueToApply)
                : box->scaleProfileInPlace(scaleApplyShape, scaleApplyPivotX, scaleApplyPivotY, dimensionValueToApply);
        scaleApplyCopy = false;
        if (ok) {
            box->reloadGPU();
            inputHandler->cancel();
        }
        dimensionValueReady   = false;
        dimensionApplyIsScale = false;
        scaleApplyShape       = nullptr;
    } else if (dimensionValueReady) {
        bool added;
        if (dimensionApplyType == GC_LENGTH) {
            double lenToApply = dimensionValueToApply;
            // Pah: kullanıcı KESME MESAFESİNİ girdi, kısıtlama ise kenarın BOYUNU
            // saklıyor. φ canlı geometriden ŞİMDİ okunur (pahın kendi açı kısıtı onu
            // zaten sabit tutuyor): kenar = 2 * a * cos(φ).
            if (dimensionApplyIsChamferEdgeDim) {
                double aDist = 0.0, phiDeg = 0.0;
                if (CornerArtifacts::chamferDisplay(box, dimensionApplyShapeA, aDist, phiDeg))
                    lenToApply = 2.0 * dimensionValueToApply * std::cos(phiDeg * M_PI / 180.0);
            }
            added = box->addLength(dimensionApplyShapeA, lenToApply);
        } else if (dimensionApplyType == GC_RADIUS) {
            added = dynamic_cast<Ellipse*>(dimensionApplyShapeA)
                ? box->addEllipseAxis(dimensionApplyShapeA, dimensionApplyGripA, dimensionValueToApply)
                : box->addRadius(dimensionApplyShapeA, dimensionValueToApply);
        } else if (dimensionApplyType == GC_ANGLE) {
            auto* axisLine = dynamic_cast<Line*>(dimensionApplyShapeA);
            if (axisLine && !dimensionApplyShapeB &&
                (dimensionApplyAxisRef == CMC_AXIS_X || dimensionApplyAxisRef == CMC_AXIS_Y))
                added = AngleConstraint::addAxisAngleFromUser(box, axisLine, dimensionApplyAxisRef, dimensionValueToApply);
            else
                added = box->addAngleFromUser(dimensionApplyShapeA, dimensionApplyShapeB,
                                              dimensionApplyAxisRef, dimensionValueToApply);
        } else {
            added = box->addDistance(dimensionApplyShapeA, dimensionApplyGripA,
                                      dimensionApplyShapeB, dimensionApplyGripB,
                                      dimensionApplyType, dimensionValueToApply,
                                      dimensionApplyAxisRef);
        }
        if (added) {
            box->reloadGPU();
            box->pushState();
        } else if (!box->hasPendingConstraintWarning()) {
            // Çözücü çelişkisi DIŞINDAKİ redler (geçersiz seçim/değer) hiçbir mesaj
            // bırakmıyordu: ekranda hiçbir şey değişmiyor, kullanıcı kısıtlamanın
            // eklendiğini sanıyordu (2026-08-21: "kabul ediliyor ama ölçü görünmüyor").
            box->reportConstraintConflict(TR("Bu ölçü bu seçime uygulanamıyor.", "This dimension cannot be applied to this selection."));
        }
        dimensionValueReady  = false;
        dimensionApplyShapeA = nullptr;
        dimensionApplyGripA  = NONE;
        dimensionApplyShapeB = nullptr;
        dimensionApplyGripB  = NONE;
    }
    // ── Sabit Nokta: grip seçildi → mevcut konumu dialog varsayılanı yap ─────
    if (pendingFixedPointShape) {
        double gx = 0.0, gy = 0.0;
        box->getGripPosition(pendingFixedPointShape, pendingFixedPointGrip, gx, gy);
        fixedPointApplyShape    = pendingFixedPointShape;
        fixedPointApplyGrip     = pendingFixedPointGrip;
        fixedPointDefaultX      = gx;
        fixedPointDefaultY      = gy;
        fixedPointAwaitingValue = true;
        pendingFixedPointShape  = nullptr;
    }
    // ── Sabit Nokta: Kotlin'den X/Y geldi → gerçek addFixedPoint çağrısı ─────
    if (fixedPointValueReady) {
        bool added = box->addFixedPoint(fixedPointApplyShape, fixedPointApplyGrip,
                                        fixedPointXToApply, fixedPointYToApply);
        if (added) {
            box->reloadGPU();
            box->pushState();
        } else if (!box->hasPendingConstraintWarning()) {
            box->reportConstraintConflict(TR("Bu nokta bu koordinata sabitlenemiyor.", "This point cannot be fixed at this coordinate."));
        }
        fixedPointValueReady = false;
        fixedPointApplyShape = nullptr;
        fixedPointApplyGrip  = NONE;
    }

    glUseProgram(this->shaderProgram);
    BasicShape::pixelsPerUnit() = unitsToPixels * zoomLevel;   // eğrilerin parça sayısı (bkz. curveSegments)
    // Ölçü ve kısıt çizgileri: tam sayı piksel (kaydırınca kalınlık titremesin), şekil çizgisinin ~1/3'ü.
    Text7SegmentRenderer::strokeWidth() = BasicShape::pixelsPerUnit() > 0.0f
        ? std::max(2.0f, std::round(0.37f * unitsToPixels)) / BasicShape::pixelsPerUnit() : 0.0f;

    glUniform1f(glGetUniformLocation(shaderProgram, "uZoomLevel"), zoomLevel);
    glUniform1f(glGetUniformLocation(shaderProgram, "uThickness"), globalThickness);
    glUniform1f(glGetUniformLocation(shaderProgram, "uUnitsToPixels"), unitsToPixels);
    glUniform2f(glGetUniformLocation(shaderProgram, "uViewport"), screenWidth, screenHeight);
    glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "projection"),
                       1, GL_FALSE, glm::value_ptr(projectionMatrix));
    glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "view"),
                       1, GL_FALSE, glm::value_ptr(viewMatrix));

    const canvas_theme::Rgb& bg = canvas_theme::background();
    glUniform1f(glGetUniformLocation(shaderProgram, "uMaxLuminance"), canvas_theme::maxLuminance(canvas_theme::kInkContrast));
    glClearColor(bg.r, bg.g, bg.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // -1. Izgara (varsa) — eksenlerden de önce, en arka planda
    if (gridEnabled) {
        AxisAndGridRenderer::drawGrid(shaderProgram, cameraPos.x, cameraPos.y,
                                      viewWidth, viewHeight, zoomLevel);
    }

    // 0. Eksen çizgileri ve orijin (şekillerden önce, arka planda)
    drawAxes();

    // 1. Önce Gövdeleri (Body) çiz
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    // Yardımcı geometri ÖNCE, gerçek şekiller ÜSTE: Döndür/Dizi omurgası kopyalanan çizgiyle aynı
    // doğrultudaysa (cırcır çarkının radyal yanağı) sonradan oluşan omurga onu örtüp mavi
    // gösteriyordu (26. teknik resim).
    for (int pass = 0; pass < 2; ++pass) {
        for (const auto& body : this->box->bodies) {
            const bool construction = body->parent && body->parent->isConstruction;
            if (construction != (pass == 0)) continue;
            // Gizli yardımcı geometri (bkz. Shape::showConstruction) hiç çizilmez.
            if (body->parent && !body->parent->isVisible()) continue;
            body->draw(shaderProgram);
        }
    }

    // 2. Sonra Noktaları (Kesişim dahil) çiz - Üstte kalsınlar
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 1);
    for (const auto& point : this->box->points) {
        if (point->parent && !point->parent->isVisible()) continue;
        point->draw(shaderProgram);
    }

    // 3. Önizlemeyi çiz
    drawingManager->drawPreview(shaderProgram);

    // 4. Kısıtlama simgelerini çiz
    drawConstraints();

    // 5. Kutu Seçimi önizlemesi (varsa)
    drawBoxSelectPreview();

    // 6. Parmak modu: artı ve kaldırınca seçilecek şey (her karede yeniden bulunur, saklanan işaretçi yok)
    if (pickAiming) drawPickAim();
}

void GLESRenderer::drawPickAim() {
    float x0, y0, x1, y1;
    screenToWorld(0.0f, 0.0f, x0, y0);
    screenToWorld(screenWidth, screenHeight, x1, y1);
    const float view[4] = {std::min(x0, x1), std::min(y0, y1), std::max(x0, x1), std::max(y0, y1)};
    AimRenderer::target(shaderProgram, box, ModeDispatcher::aimTarget(this, aimWorldX, aimWorldY), zoomLevel, view);
    std::vector<float> v;
    if (currentMode == ARRAY && arrayFirstShape) AimRenderer::line(v, arrayFirstX, arrayFirstY, aimWorldX, aimWorldY);   // adım vektörü
    AimRenderer::cross(v, aimWorldX, aimWorldY, zoomLevel);
    AimRenderer::draw(shaderProgram, v);
}

bool GLESRenderer::constraintDimensionSegment(const GeometricConstraint& gc,
                                              float& x1, float& y1, float& x2, float& y2) const {
    return ConstraintHitTester::constraintDimensionSegment(gc, zoomLevel, x1, y1, x2, y2);
}

bool GLESRenderer::constraintAngleWedge(const GeometricConstraint& gc,
                                        float& vx, float& vy, float& fromRad, float& sweepRad) const {
    return ConstraintHitTester::constraintAngleWedge(gc, vx, vy, fromRad, sweepRad);
}

bool GLESRenderer::constraintIconAnchor(const GeometricConstraint& gc, int side,
                                        float& outX, float& outY) const {
    return ConstraintHitTester::constraintIconAnchor(gc, side, zoomLevel, outX, outY);
}

void GLESRenderer::drawConstraints() {
    // Görünen dünya dikdörtgeni — ölçü etiketleri ekran dışına itilmesin.
    float x0, y0, x1, y1;
    screenToWorld(0.0f, 0.0f, x0, y0);
    screenToWorld(screenWidth, screenHeight, x1, y1);
    const float view[4] = {std::min(x0, x1), std::min(y0, y1), std::max(x0, x1), std::max(y0, y1)};
    ConstraintRenderer::drawConstraints(box, zoomLevel, shaderProgram, view);
}

