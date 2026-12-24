#include "InputHandler.h"
#include "../storage/ShapeRepository.h"
#include "../constraints/ConstraintList.h"
#include <algorithm>
#include <vector>
#include "../utils/Utils.h"
#include <cmath>
#include "../utils/Lang.h"

InputHandler::InputHandler(ShapeBox* box) {
    this->box = box;
}

void InputHandler::handlePan(int action, float x, float y,
                             float screenWidth, float screenHeight,
                             float viewWidth, float viewHeight,
                             float zoomLevel, glm::vec2& cameraPos,
                             std::function<void()> updateViewMatrix) {
    if (action == 0) { // ACTION_DOWN
        lastTouchPos = glm::vec2(x, y);
        isPanning = true;
    }
    else if (action == 2 && isPanning) { // ACTION_MOVE
        float dist = glm::distance(lastTouchPos, glm::vec2(x, y));
        if (dist > (screenWidth * 0.1f)) {
            lastTouchPos = glm::vec2(x, y);
            return;
        }

        float deltaX = x - lastTouchPos.x;
        float deltaY = y - lastTouchPos.y;
        float worldDeltaX = (deltaX / screenWidth) * viewWidth / zoomLevel;
        float worldDeltaY = (deltaY / screenHeight) * viewHeight / zoomLevel;

        cameraPos.x -= worldDeltaX;
        cameraPos.y += worldDeltaY;

        lastTouchPos = glm::vec2(x, y);
        updateViewMatrix();
    }
    else if (action == 1) { // ACTION_UP
        isPanning = false;
    }
}

void InputHandler::handleZoom(float focalX, float focalY, float scaleFactor,
                              float screenWidth, float screenHeight,
                              float viewWidth, float viewHeight,
                              float& zoomLevel, glm::vec2& cameraPos,
                              std::function<void()> updateViewMatrix) {
    auto screenToWorld = [&](float sx, float sy, float& wx, float& wy) {
        float ndcX = (sx / screenWidth) * 2.0f - 1.0f;
        float ndcY = 1.0f - (sy / screenHeight) * 2.0f;
        wx = (ndcX * (viewWidth / 2.0f) / zoomLevel) + cameraPos.x;
        wy = (ndcY * (viewHeight / 2.0f) / zoomLevel) + cameraPos.y;
    };

    float worldXBefore, worldYBefore;
    screenToWorld(focalX, focalY, worldXBefore, worldYBefore);

    zoomLevel *= scaleFactor;
    if (zoomLevel < MIN_ZOOM) zoomLevel = MIN_ZOOM;
    if (zoomLevel > MAX_ZOOM) zoomLevel = MAX_ZOOM;

    updateViewMatrix();

    float worldXAfter, worldYAfter;
    screenToWorld(focalX, focalY, worldXAfter, worldYAfter);

    cameraPos.x += (worldXBefore - worldXAfter);
    cameraPos.y += (worldYBefore - worldYAfter);

    updateViewMatrix();
}

void InputHandler::handleMove(int action, float worldX, float worldY, float zoomLevel,
                              PendingUpdate& nextUpdate,
                              bool& multiDragPending, float& multiDragDX, float& multiDragDY) {
    if (action == 0) { // ACTION_DOWN
        float tolerance = selectTolerance / (zoomLevel > 1e-6f ? zoomLevel : 1.0f);

        // Seçim durumu, findShapeAt'TEN ÖNCE okunur. `Basic_*::hitTest` isabet edince
        // `isSelected`'ı TOGGLE eder (yan etkili hit-test), yani findShapeAt'ten SONRA
        // okunan seçim durumu kullanıcının niyetini DEĞİL, o dokunuşun kendi etkisini
        // yansıtır. Aşağıdaki çoklu-taşıma kararı bu yüzden burada alınan anlık
        // görüntüye dayanır.
        std::vector<Shape*> selectedBefore;
        for (auto* s : box->shapes) if (s->isSelected()) selectedBefore.push_back(s);

        activeSelection = box->findShapeAt(worldX, worldY, tolerance);
        // Üst üste duran uçlar: bu noktada döngü sürüyorsa en son seçilen uçla başla (bkz. pickCycleValid).
        downSticky = false; downMoved = false; downX = worldX; downY = worldY; downTol = tolerance;
        if (pickCycleValid && activeSelection.bShape && activeSelection.bShape->parent &&
            std::hypot(worldX - pickCycleX, worldY - pickCycleY) <= tolerance) {
            const auto cl = ShapeRepository::gripsAtSamePoint(box, activeSelection.bShape->parent, activeSelection.part, tolerance);
            for (const auto& c : cl)
                if (c.bShape->parent == pickCycleShape && c.part == pickCyclePart) {
                    box->clearAllSelections();
                    c.bShape->isSelected = true;
                    activeSelection = c;
                    downSticky = true;
                    break;
                }
        }
        if (!downSticky) pickCycleValid = false;
        // Şekilde ya YALNIZ dokunulan parça seçilidir ya da hiçbiri (2026-12-23). Kutuyla bütünü seçilen şekle dokununca gövde
        // griye dönüyor ama uçları seçili kalıyordu: seçimden çıkarılmış görünen şekil çöp kutusuyla SİLİNİYORDU.
        if (activeSelection.bShape && activeSelection.bShape->parent) {
            const bool on = activeSelection.bShape->isSelected;
            activeSelection.bShape->parent->clearSelection();
            activeSelection.bShape->isSelected = on;
        }

        fromHandle = false;
        beginDrag(worldX, worldY, selectedBefore);
    }
    else if (action == 2) { // ACTION_MOVE
        if (!downMoved && std::hypot(worldX - downX, worldY - downY) > 0.5f * downTol) {
            downMoved = true; pickCycleValid = false;
            // Seçili şekle dokunmak seçimini kaldırır; sürüklenirse seçili KALIR (taşı / sil düğmeleri kaybolmasın).
            if (activeSelection.bShape) {
                if (multiDragActive) ShapeRepository::selectWholeShape(activeSelection.bShape->parent);   // topluca seçilmişti
                else activeSelection.bShape->isSelected = true;
            }
        }
        // Seçmek OYNATMAZ (2026-12-17): eşik aşılmadan sürükleme başlamaz. Eskiden kıpırdamayan parmak bile çözücüyü
        // çalıştırıp 1e-15'lik artıkla geçmişe görünmez bir geri alma adımı yazıyor, titreyen parmak şekli kaydırıyordu.
        if (!downMoved) return;
        if (multiDragActive) {
            // GERÇEK öteleme (GL çağrıları içerir) BURADA YAPILMAZ — dokunma thread'inde
            // EGL context YOK. Sadece delta biriktirilir; asıl iş GL thread'inde
            // (ModeDispatcher::processPendingUpdates) ShapeBox::translateSelectedBy ile
            // yapılır (nextUpdate/tek-şekil sürüklemesiyle AYNI erteleme deseni).
            // Kare gecikirse iki hareket tek kareye düşer: henüz işlenmemiş delta BİRİKİR (eskiden kayboluyor, seçim geride kalıyordu).
            multiDragDX = (multiDragPending ? multiDragDX : 0.f) + worldX - multiDragLastPos.x;
            multiDragDY = (multiDragPending ? multiDragDY : 0.f) + worldY - multiDragLastPos.y;
            multiDragPending = true;
            multiDragLastPos = glm::vec2(worldX, worldY);
            return;
        }
        if (activeSelection.bShape != nullptr && !dragBlocked) {
            nextUpdate.shape = activeSelection.bShape->parent;
            nextUpdate.part = activeSelection.part;
            nextUpdate.x = worldX;
            nextUpdate.y = worldY;
            nextUpdate.active = true;
        }
    }
    else if (action == 1) { // ACTION_UP
        if (multiDragActive) {
            multiDragActive = false;
            lastMovedShape = activeSelection.bShape ? activeSelection.bShape->parent : nullptr;     // kesişim noktaları yenilensin
            activeSelection = {nullptr, ShapeType::NONE};     // kalırsa taşı / sil düğmeleri "hâlâ sürükleniyor" sanıp dönmez
            box->pushState();
            return;
        }
        // Üst üste duran uçlar: sürüklemesiz dokunuş. Aynı noktada ≥ 2 uç varsa ilk dokunuş döngüyü başlatır, sonrakiler
        // sıradaki uca geçer; seçim ve bilgi mesajı ("Daire 2 (merkez) · 2/2") güncellenir.
        if (!downMoved && !fromHandle && activeSelection.bShape && activeSelection.bShape->parent) {
            const auto cl = ShapeRepository::gripsAtSamePoint(box, activeSelection.bShape->parent, activeSelection.part, downTol);
            size_t k = cl.size();
            for (size_t i = 0; i < cl.size(); ++i)
                if (cl[i].bShape == activeSelection.bShape && cl[i].part == activeSelection.part) { k = i; break; }
            if (cl.size() >= 2 && k < cl.size()) {
                if (downSticky) k = (k + 1) % cl.size();
                box->clearAllSelections();
                cl[k].bShape->isSelected = true;
                pickCycleValid = true; pickCycleX = downX; pickCycleY = downY;
                pickCycleShape = cl[k].bShape->parent; pickCyclePart = cl[k].part;
                box->pendingPickInfo = ConstraintList::gripLabel(box, pickCycleShape, (int)pickCyclePart) + " · " +
                                       std::to_string(k + 1) + "/" + std::to_string(cl.size()) +
                                       (downSticky ? "" : TR(" — sıradaki için aynı noktaya tekrar dokunun", " — tap the same point again for the next one"));
            } else {
                pickCycleValid = false;
            }
        }
        if (activeSelection.bShape != nullptr) {
            lastMovedShape = activeSelection.bShape->parent;
            box->pushState();
        } else {
            lastMovedShape = nullptr;
        }
        activeSelection = {nullptr, ShapeType::NONE};
    }
}

void InputHandler::beginDrag(float worldX, float worldY, const std::vector<Shape*>& selectedBefore) {
    dragOffsetX = 0;
    dragOffsetY = 0;
    multiDragActive = false;
    dragBlocked = false;

    // Sürükleme oturumunu ta BAŞINDAN tohumla: ConstraintSolver'daki rijit
    // kaydırma hazırlığı (prepareDraggedGrip) bir kareden diğerine parmağın ne
    // kadar kaydığını bilmek zorunda. Tohumlanmazsa İLK kare farkı hesaplayamaz
    // ve o karede şekil bir miktar kısalır (ölçüldü: 65.3 → 61.9, sonraki kareler
    // tamamen sabit). Burada tohumlayınca ilk kare de rijit olur.
    box->dragTrackValid = false;
    box->bodyDragPrevValid = false;   // yeni gövde sürüklemesi (bkz. ConstraintSolver.cpp, retranslateBodyDrag)
    box->bodyDragGrabPreset = false;
    if (activeSelection.bShape != nullptr) {
        Shape* ds = activeSelection.bShape->parent;
        box->beginBodyDragGrab(ds, activeSelection.part, worldX, worldY);   // tutulan nokta: başlangıç pozundan
        double gx, gy;
        if (box->getGripPosition(ds, activeSelection.part, gx, gy)) {
            box->dragTrackShape = ds;
            box->dragTrackPart  = activeSelection.part;
            box->dragTrackX     = gx;
            box->dragTrackY     = gy;
            box->dragTrackValid = true;
        }
    }

    // Dokunulan şekil BU DOKUNUŞTAN ÖNCE de seçiliyse VE o sırada ≥2 şekil seçiliyse:
    // bu BİLİNÇLİ bir çoklu seçim taşımasıdır — tek-şekil solver yoluna hiç girilmez
    // (aşağıdaki dragOffset hesapları da bu durumda kullanılmaz, translateSelectedBy
    // kendi deltasını kullanır).
    //
    // KOŞUL "ÖNCE"YE BAKAR (2026-08-29). Eskiden findShapeAt'TEN SONRAKİ duruma
    // bakılıyordu ve `hitTest`in toggle yan etkisi yüzünden mantık TERSİNE dönmüştü:
    // seçili OLMAYAN bir şekle dokunmak onu seçili yapıp koşulu SAĞLIYOR, seçili
    // olana dokunmak ise seçimi kaldırıp koşulu BOZUYORDU. Sonucu kullanıcı bildirdi
    // (üç çizgili senaryo): bir çizgiyi sürükledikten sonra o çizgi SEÇİLİ KALIYOR,
    // ardından İKİNCİ bir çizgiyi sürüklemek çoklu-taşımaya sapıyor ve
    // `translateSelectedBy` İKİ ŞEKLİ BİRDEN, kısıtlamaları HİÇ ÇÖZMEDEN rijit
    // ötelediği için eskiz bozuluyordu ("önce ikinciyi sonra üçüncüyü sürükledim,
    // bozuluyor" / "üçüncüyü hareket ettirdiğimde ikinci de hareket ediyor").
    //
    // NOT: kısıtlamalı komşunun sürüklenen şekli TAKİP etmesi bu yolla DEĞİL,
    // tek-şekil çözücü yoluyla olur (ölçüldü: iki daire merkezi arasında yatay
    // mesafe 120 varken birini 100 birim çekmek ötekini 99.99 birim getiriyor).
    // Yani buradaki daraltma o davranışı bozmaz, tam tersine sürüklemeyi onu
    // sağlayan yola sokar.
    Shape* touchedShape = activeSelection.bShape ? activeSelection.bShape->parent : nullptr;
    bool touchedWasSelected =
        touchedShape && std::find(selectedBefore.begin(), selectedBefore.end(),
                                  touchedShape) != selectedBefore.end();
    if (touchedWasSelected && selectedBefore.size() >= 2) {
        multiDragActive = true;
        multiDragLastPos = glm::vec2(worldX, worldY);
        return;
    }
    // Tek-şekil sürüklemesi: BAŞKA şekillerin seçimi silinir. Sürükleme bittiğinde
    // şekil seçili KALDIĞI için (hitTest toggle'ı), bu temizlik olmadan seçim
    // dokunuştan dokunuşa SESSİZCE birikip yukarıdaki çoklu-taşıma dalını
    // tetikliyordu.
    if (touchedShape) box->clearSelectionsExcept(touchedShape);

    // Türetilmiş (kesişim/teğetlik) noktalar SEÇİLEBİLİR ama SÜRÜKLENEMEZ.
    // Kullanıcı bu noktalara ihtiyaç duyuyor (konumunu görmek, oraya çakışıklık
    // vermek) — bu yüzden hit-test önceliğinde gövdelerin ÜSTÜNDELER ve dokununca
    // seçiliyorlar. Ama konumları hesaplanmış bir SONUÇtur: sürüklenirlerse hiçbir
    // kısıtlama onları tutmaz, serbestçe kayıp bayat kalırlar (2026-08-29'da
    // kullanıcının "nokta ayrı bir şekilde sürükleniyor" dediği hata buydu).
    dragBlocked = (touchedShape && box->isDerivedIntersectionPoint(touchedShape));

    if (activeSelection.part == ShapeType::BODY_LINE) {
        Line* line = static_cast<Line*>(activeSelection.bShape->parent);
        dragOffsetX = line->x1 - worldX;
        dragOffsetY = line->y1 - worldY;
    } else if (activeSelection.part == ShapeType::BODY_ARC) {
        Arc* arc = static_cast<Arc*>(activeSelection.bShape->parent);
        dragOffsetX = arc->getCenterX() - worldX;
        dragOffsetY = arc->getCenterY() - worldY;
    } else if (activeSelection.part == ShapeType::CENTER_POINT_RING) {
        Ring* ring = static_cast<Ring*>(activeSelection.bShape->parent);
        dragOffsetX = ring->getCenterX() - worldX;
        dragOffsetY = ring->getCenterY() - worldY;
    } else if (activeSelection.part == ShapeType::BODY_ELLIPSE ||
               activeSelection.part == ShapeType::CENTER_POINT_ELLIPSE) {
        Ellipse* ellipse = static_cast<Ellipse*>(activeSelection.bShape->parent);
        dragOffsetX = ellipse->cx - worldX;
        dragOffsetY = ellipse->cy - worldY;
    }
}

// TAŞI tutamağı: isabet testi yok, seçili olan tutulmuş sayılır. (x, y) şeklin ÜSTÜNDE bir nokta; parmak başka yerdedir.
void InputHandler::beginSelectedDrag(const SelectionResult& sel, float worldX, float worldY, float zoomLevel) {
    std::vector<Shape*> selected;
    for (auto* s : box->shapes) if (s->isSelected()) selected.push_back(s);
    activeSelection = sel;
    downSticky = false; downMoved = false; fromHandle = true;
    downX = worldX; downY = worldY; downTol = selectTolerance / (zoomLevel > 1e-6f ? zoomLevel : 1.0f);
    beginDrag(worldX, worldY, selected);
}

void InputHandler::cancel() {
    isPanning = false;
    multiDragActive = false;
    activeSelection = {nullptr, ShapeType::NONE};
}