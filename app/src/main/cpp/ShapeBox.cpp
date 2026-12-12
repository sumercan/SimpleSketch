//
// Created by sumercan on 30.01.2026.
//

#include "ShapeBox.h"
#include <unordered_set>
#include "editing/TrimTool.h"
#include "editing/ExtendTool.h"
#include "editing/FilletTool.h"
#include "editing/ChamferTool.h"
#include "editing/OffsetTool.h"
#include "editing/MirrorTool.h"
#include "editing/ArrayTool.h"
#include "editing/RotateTool.h"
#include "editing/ScaleTool.h"
#include "editing/IntersectionManager.h"
#include "constraints/solver/ConstraintSolver.h"
#include "constraints/types/CoincidentConstraint.h"
#include "constraints/types/GeometricConstraints.h"
#include "constraints/types/DimensionalConstraints.h"
#include "constraints/types/AngleConstraint.h"
#include "constraints/types/PointOnShapeConstraint.h"
#include "constraints/ConstraintList.h"
#include "storage/ShapeRepository.h"
#include "storage/HistoryManager.h"
#include "storage/JsonSerializer.h"
#include "utils/Lang.h"

ShapeBox::ShapeBox() = default;

ShapeBox::~ShapeBox() {
    for (auto s : shapes) delete s;
    shapes.clear();
}

// ── Şekil deposu (storage/ShapeRepository) ───────────────────────────────────

Point* ShapeBox::create_point(double x, double y, float r, float g, float b, float s) {
    return ShapeRepository::create_point(this, x, y, r, g, b, s);
}

Line* ShapeBox::create_line(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b) {
    return ShapeRepository::create_line(this, x1, y1, x2, y2, thickness, r, g, b);
}

Arc* ShapeBox::create_arc(double cx, double cy, double sx, double sy, double ex, double ey,
                          float thickness, float r, float g, float b) {
    return ShapeRepository::create_arc(this, cx, cy, sx, sy, ex, ey, thickness, r, g, b);
}

Ring* ShapeBox::create_ring(double x, double y, double radius, float thickness, int segments, float r, float g, float b) {
    return ShapeRepository::create_ring(this, x, y, radius, thickness, segments, r, g, b);
}

void ShapeBox::create_rect(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b) {
    ShapeRepository::create_rect(this, x1, y1, x2, y2, thickness, r, g, b);
}

bool ShapeBox::create_polygon(double cx, double cy, double radius, int sides, float thickness, float r, float g, float b) {
    return ShapeRepository::create_polygon(this, cx, cy, radius, sides, thickness, r, g, b);
}

Ellipse* ShapeBox::create_ellipse(double cx, double cy, double rx, double ry, float thickness, int segments, float r, float g, float b) {
    return ShapeRepository::create_ellipse(this, cx, cy, rx, ry, thickness, segments, r, g, b);
}

void ShapeBox::reloadGPU() {
    ShapeRepository::reloadGPU(this);
}

SelectionResult ShapeBox::findShapeAt(float worldX, float worldY, float tolerance) {
    return ShapeRepository::findShapeAt(this, worldX, worldY, tolerance);
}

SelectionResult ShapeBox::findShapeNearestBody(float worldX, float worldY, float tolerance) {
    return ShapeRepository::findShapeNearestBody(this, worldX, worldY, tolerance);
}

void ShapeBox::deleteSelected() {
    ShapeRepository::deleteSelected(this);
}

void ShapeBox::toggleConstructionSelected() {
    ShapeRepository::toggleConstructionSelected(this);
}

void ShapeBox::setShowConstruction(bool show) {
    Shape::showConstruction = show;
    // Gizlenen şekil SEÇİLİ kalmamalı: sonra "Seçileni Sil" ya da çoklu taşıma
    // görünmeyen bir şekli sessizce yakalardı. (Görünürken çalıştırmak zararsız —
    // isVisible() hepsinde true döner.)
    for (auto* s : shapes) if (!s->isVisible()) s->clearSelection();
}

void ShapeBox::selectInBox(float minX, float minY, float maxX, float maxY) {
    ShapeRepository::selectInBox(this, minX, minY, maxX, maxY);
}

void ShapeBox::translateSelectedBy(double dx, double dy) {
    ShapeRepository::translateSelectedBy(this, dx, dy);
}

void ShapeBox::clearAllSelections() {
    ShapeRepository::clearAllSelections(this);
}

void ShapeBox::clearSelectionsExcept(Shape* keep) {
    ShapeRepository::clearSelectionsExcept(this, keep);
}

bool ShapeBox::isDerivedIntersectionPoint(Shape* shape) const {
    return ShapeRepository::isDerivedIntersectionPoint(this, shape);
}

bool ShapeBox::promoteDerivedPoint(Shape* shape) {
    return ShapeRepository::promoteDerivedPoint(this, shape);
}

bool ShapeBox::hasAnyConstraintReferencing(Shape* shape) const {
    return ShapeRepository::hasAnyConstraintReferencing(this, shape);
}

std::string ShapeBox::getSelectedShapeInfo() const {
    return ShapeRepository::getSelectedShapeInfo(this);
}

void ShapeBox::clear() {
    ShapeRepository::clear(this);
}

// ── Serileştirme (storage/JsonSerializer) ────────────────────────────────────

std::string ShapeBox::save() {
    return JsonSerializer::save(this);
}

bool ShapeBox::load(const std::string& data, bool recalculate) {
    bool ok = JsonSerializer::loadShapes(this, data);
    if (!ok) return false;
    if (recalculate) recalculateAll();   // taban yazılmadan ÖNCE (bkz. ShapeBox.h)
    HistoryManager::reset(this);
    return true;
}

// ── Geçmiş (storage/HistoryManager) ──────────────────────────────────────────

// Her kullanıcı işleminin SONU. Çakışıklığın kapsadığı (fazlalık) "Nokta Şekil Üzerinde" kısıtları burada temizlenir —
// yüklemedeki onarımla (JsonSerializer::load) AYNI kural: yoksa oturum ile yeniden açılmış dosya farklı kısıt kümesiyle
// çalışıyordu, oturumdaki fazlalık sistemi gereksiz yere aşırı kısıtlı yapıyordu (Kırp sonrası; köşeyi kendi kenarına
// bağlama — 2026-11-25, rastgele senaryo üreteci; docs/history/h6).
void ShapeBox::pushState() {
    CoincidentConstraint::dropRedundantPointOnShape(this);
    ConstraintSolver::recordJointSides(this);   // eklem tarafı hafızası her işlemin sonunda (yüklemeyle aynı kural)
    HistoryManager::pushState(this);
    ConstraintSolver::updateFullyConstrainedFlags(this);
}

void ShapeBox::undo() {
    HistoryManager::undo(this);
    ConstraintSolver::updateFullyConstrainedFlags(this);
}

void ShapeBox::redo() {
    HistoryManager::redo(this);
    ConstraintSolver::updateFullyConstrainedFlags(this);
}

std::string ShapeBox::consumeConstraintWarning() {
    std::string msg = pendingConstraintWarning;
    pendingConstraintWarning.clear();
    return msg;
}

// ── Delegasyon Metotları ─────────────────────────────────────────────────────

// Kırp'ın tutarlılık kapısı reddederse (bkz. TrimTool::trimAt sonu) sahne parçalanmış hâlde kalır: işlem öncesi KAYITTAN
// geri yüklenir (extendAt ile aynı).
bool ShapeBox::trimAt(Shape* target, double worldX, double worldY) {
    const std::string before = save();
    const HistoryState historyBefore = history;
    if (TrimTool::trimAt(this, target, worldX, worldY)) return true;
    if (save() != before) restoreSceneFrom(before, historyBefore, pendingConstraintWarning);
    return false;
}

// Uzat'ın tutarlılık kapısı reddederse (bkz. ExtendTool::extendAt 7.) sahne bağlar değişmiş hâlde kalır: işlem öncesi
// KAYITTAN geri yüklenir (runCornerToolGuarded ile aynı yol; şekil işaretçileri değişir → sceneRestored_).
bool ShapeBox::extendAt(Shape* target, double worldX, double worldY) {
    const std::string before = save();
    const HistoryState historyBefore = history;
    if (ExtendTool::extendAt(this, target, worldX, worldY)) return true;
    if (save() != before) restoreSceneFrom(before, historyBefore, pendingConstraintWarning);
    return false;
}

void ShapeBox::restoreSceneFrom(const std::string& before, const HistoryState& historyBefore, std::string msg) {
    JsonSerializer::loadShapes(this, before);
    ShapeRepository::reloadGPU(this);
    history = historyBefore;
    ConstraintSolver::updateFullyConstrainedFlags(this);
    sceneRestored_ = true;
    pendingConstraintWarning.clear();
    reportConstraintConflict(msg);
}

void ShapeBox::releaseConstraintsForEndpointMove(Shape* target, ShapeType movedGrip) {
    ExtendTool::releaseConstraintsForEndpointMove(this, target, movedGrip);
}

// YUVARLAT / PAH TUTARLILIK KAPISI (2026-11-26, rastgele senaryo üreteci tohum 11; docs/history/h6). Araç yayı/kenarı
// teğet + çakışıklıkla ÇÖZMEDEN bağlar, sonra ölçüyü (Yarıçap/Uzunluk) ekler; ölçü kapısı (DimensionEditGuard) o anki
// alt-grafı "önceden tutarsız" (eski dosya) sayıp muaf tutuyordu. Ölçüldü: dikey çizgi + yay köşesine R 6.04 →
// yan zincirdeki 7 birimlik çizgi 755'e fırladı, Paralel 2.6e-3 artıkla bozuk kaldı, UYARI YOK. Kullanıcı kararı:
// tutarsızsa REDDET + GERİ AL. Araç şekil silip yarattığı için geri dönüş alt-graf anlık görüntüsüyle değil, işlem
// öncesi KAYITLA (Geri Al ile aynı yol) yapılır; geçmiş de işlem öncesine döner. Önceden tutarsız alt-graf muaftır.
template <class Op>
bool ShapeBox::runCornerToolGuarded(Shape* shapeA, Shape* shapeB, const std::string& conflictMsg, Op op) {
    const bool preOk = ConstraintSolver::isSubgraphConsistent(this, shapeA) &&
                       (!shapeB || ConstraintSolver::isSubgraphConsistent(this, shapeB));
    if (!preOk) return op();
    ConstraintSolver::ConsistencyScale pre = ConstraintSolver::subgraphScale(this, shapeA);
    if (shapeB) pre.span = std::max(pre.span, ConstraintSolver::subgraphScale(this, shapeB).span);
    const std::string before = save();
    const HistoryState historyBefore = history;
    const std::unordered_set<Shape*> old(shapes.begin(), shapes.end());
    if (!op()) return false;
    // Yeni şekiller (yay / pah kenarı) iki tarafı da bağlar: onların alt-grafı işlemin bütün etkisini kapsar.
    for (Shape* s : shapes) {
        if (old.count(s)) continue;
        if (ConstraintSolver::isSubgraphConsistentAtScale(this, s, pre)) continue;
        restoreSceneFrom(before, historyBefore, conflictMsg);
        return false;
    }
    return true;
}

bool ShapeBox::runCornerToolGuardedFn(Shape* shapeA, Shape* shapeB, const std::string& conflictMsg,
                                      const std::function<bool()>& op) {
    return runCornerToolGuarded(shapeA, shapeB, conflictMsg, [&] { return op(); });
}

bool ShapeBox::filletAt(Shape* shapeA, double touchAX, double touchAY,
                        Shape* shapeB, double touchBX, double touchBY, double radius) {
    return runCornerToolGuarded(shapeA, shapeB,
        TR("Yuvarlatma uygulanamadı: bu yarıçapla çevredeki kısıtlamalar sağlanamıyor.", "Fillet could not be applied: the surrounding constraints cannot be satisfied with this radius."), [&] {
        return FilletTool::filletAt(this, shapeA, touchAX, touchAY, shapeB, touchBX, touchBY, radius); });
}

bool ShapeBox::chamferAt(Shape* shapeA, double touchAX, double touchAY,
                         Shape* shapeB, double touchBX, double touchBY, double distance) {
    return runCornerToolGuarded(shapeA, shapeB,
        TR("Pah uygulanamadı: bu mesafeyle çevredeki kısıtlamalar sağlanamıyor.", "Chamfer could not be applied: the surrounding constraints cannot be satisfied with this distance."), [&] {
        return ChamferTool::chamferAt(this, shapeA, touchAX, touchAY, shapeB, touchBX, touchBY, distance); });
}

bool ShapeBox::offsetAt(Shape* target, double touchX, double touchY, double distance) {
    return OffsetTool::offsetAt(this, target, touchX, touchY, distance);
}

bool ShapeBox::mirrorAt(Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef) {
    return MirrorTool::mirrorAt(this, target, axisLine, axisRef);
}

bool ShapeBox::mirrorProfileAt(Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef) {
    return MirrorTool::mirrorProfileAt(this, target, axisLine, axisRef);
}

bool ShapeBox::arrayAt(Shape* target, double dx, double dy, int count) {
    return ArrayTool::arrayAt(this, target, dx, dy, count);
}

bool ShapeBox::rotateAt(Shape* target, double pivotX, double pivotY, double stepDeg, int count) {
    return RotateTool::rotateAt(this, target, pivotX, pivotY, stepDeg, count);
}

bool ShapeBox::scaleAt(Shape* target, double pivotX, double pivotY, double factor) {
    return ScaleTool::scaleAt(this, target, pivotX, pivotY, factor);
}
bool ShapeBox::scaleProfileInPlace(Shape* target, double pivotX, double pivotY, double factor) {
    return ScaleTool::scaleProfileInPlace(this, target, pivotX, pivotY, factor);
}

void ShapeBox::addIntersection(Shape* shapeA, Shape* shapeB, bool keepEmptyRecord) {
    IntersectionManager::addIntersection(this, shapeA, shapeB, keepEmptyRecord);
}

void ShapeBox::removeIntersectionsOf(Shape* shape) {
    IntersectionManager::removeIntersectionsOf(this, shape);
}

void ShapeBox::clearIntersectionPointsOf(Shape* shape) {
    IntersectionManager::clearIntersectionPointsOf(this, shape);
}

void ShapeBox::recalcIntersectionsOf(Shape* shape) {
    IntersectionManager::recalcIntersectionsOf(this, shape);
}

// TERFİ NOKTASI (bkz. ShapeRepository::promoteDerivedPoint). Bir kısıtlama türetilmiş
// bir kesişim noktasına bağlandığı anda o nokta artık "yan ürün" değildir; kaydından
// sökülür, normal bir kullanıcı Nokta'sı olur — ve doğduğu iki şekle PointOnShape ile
// bağlanır ki "şu ikisinin kesişimi" anlamı kaybolmasın.
//
// Kısıtlama ekleyen tüm yollar bu cepheden geçtiği için (doğrudan modül çağrısı YOK,
// 2026-08-30'da doğrulandı) terfi kontrolü burada TEK YERDE toplanabiliyor.
//
// TERFİ, ASIL KISITLAMADAN ÖNCE YAPILIR — sıra sonucu belirliyor (2026-08-30'da
// ölçüldü). Sonra yapıldığında kısıtlama ekleme önce noktayı TEK BAŞINA hedefine
// taşıyor (ör. orijine), host bağları ancak ondan sonra kuruluyor ve çözücü çizgileri
// 72 birim öteden toplamaya çalışıyordu: sapma kapanmıyor, çizgiler tanınmayacak
// kadar deforme oluyordu (dikey çizginin boyu 80'den 260'a çıkmıştı). Önce
// bağlandığında nokta ile çizgileri kısıtlama ekleme kendi rijit ön-ötelemesiyle
// BİRLİKTE taşıyor.
//
// Bunun bedeli bilinçli kabul edildi: kısıtlama REDDEDİLİRSE de nokta terfi etmiş
// kalır. Zararsız — nokta anlamını koruyor (host bağları duruyor), yalnızca artık
// sürüklenebilir ve kaydediliyor; kullanıcı zaten onu kullanmak istediğini beyan etti.
bool ShapeBox::addCoincident(Shape* a, ShapeType aType, Shape* b, ShapeType bType) {
    promoteDerivedPoint(a); promoteDerivedPoint(b);
    return CoincidentConstraint::addCoincident(this, a, aType, b, bType);
}

bool ShapeBox::linkCoincident(Shape* a, ShapeType aType, Shape* b, ShapeType bType) {
    promoteDerivedPoint(a); promoteDerivedPoint(b);
    return CoincidentConstraint::linkCoincident(this, a, aType, b, bType);
}

bool ShapeBox::addCoincidentToAxis(CoincidentMasterCategory category, Shape* slave, ShapeType slaveType) {
    promoteDerivedPoint(slave);
    return CoincidentConstraint::addCoincidentToAxis(this, category, slave, slaveType);
}

void ShapeBox::removeConstraintsFor(Shape* shape) {
    CoincidentConstraint::removeConstraintsFor(this, shape);
}

bool ShapeBox::removeCoincidentGroupAt(int index) {
    return CoincidentConstraint::removeCoincidentGroupAt(this, index);
}

bool ShapeBox::removeGeometricConstraintAt(int index) {
    return GeometricConstraints::removeGeometricConstraintAt(this, index);
}

void ShapeBox::enforceConstraints(Shape* movedShape, ShapeType draggedPart) {
    ConstraintSolver::enforceConstraints(this, movedShape, draggedPart);
}

bool ShapeBox::enforceConstraintsStrict(Shape* movedShape, ShapeType draggedPart) {
    return ConstraintSolver::enforceConstraintsStrict(this, movedShape, draggedPart);
}

double ShapeBox::recalculateAll() {
    return ConstraintSolver::recalculateAll(this);
}

std::string ShapeBox::constraintListText() const          { return ConstraintList::describe(this); }
bool ShapeBox::setConstraintHidden(char k, int i, bool h)  { return ConstraintList::setHidden(this, k, i, h); }
bool ShapeBox::removeConstraintFromList(char k, int i)     { return ConstraintList::removeAt(this, k, i); }
bool ShapeBox::selectShapesOfConstraint(char k, int i)     { return ConstraintList::selectShapesOf(this, k, i); }
void ShapeBox::setAllConstraintsHidden(bool h)             { ConstraintList::setAllHidden(this, h); }

bool ShapeBox::getGripPosition(Shape* shape, ShapeType type, double& outX, double& outY) const {
    return CoincidentConstraint::getGripPosition(this, shape, type, outX, outY);
}

bool ShapeBox::hasAxisPinnedGrip(Shape* shape) const {
    return CoincidentConstraint::hasAxisPinnedGrip(this, shape);
}

bool ShapeBox::isBodyDragBlockedByPin(Shape* shape, ShapeType part) const {
    return CoincidentConstraint::isBodyDragBlockedByPin(this, shape, part);
}

void ShapeBox::beginBodyDragGrab(Shape* s, ShapeType part, double fx, double fy) {
    bodyDragGrabPreset = false; bodyDragGrabPresetShape = nullptr;
    dragAcceptedHistory.clear(); dragOpenSnapshot = DragOpenSnapshot();   // yeni sürükleme: birleşme bekçisi sıfırdan
    auto* l = dynamic_cast<Line*>(s);
    if (!l || part != BODY_LINE) return;
    const double dx = l->x2 - l->x1, dy = l->y2 - l->y1, L2 = dx * dx + dy * dy;
    if (L2 < 1e-18) return;
    const double L = std::sqrt(L2);
    bodyDragLen0 = L;
    bodyDragGrabS = ((fx - l->x1) * dx + (fy - l->y1) * dy) / L2;
    bodyDragGrabH = ((fx - l->x1) * (-dy) + (fy - l->y1) * dx) / L;
    bodyDragGrabPreset = true; bodyDragGrabPresetShape = s;
}

void ShapeBox::projectBodyDragOntoPinnedAxis(Shape* shape, ShapeType part) {
    CoincidentConstraint::projectBodyDragOntoPinnedAxis(this, shape, part);
}

std::vector<std::pair<double,double>> ShapeBox::getAllGripPositions(Shape* exclude) const {
    return CoincidentConstraint::getAllGripPositions(this, exclude);
}

int ShapeBox::findGroupFor(Shape* shape, ShapeType type) const {
    return CoincidentConstraint::findGroupFor(this, shape, type);
}

CoincidentMasterCategory ShapeBox::gripPinCategory(Shape* shape, ShapeType type) const {
    return CoincidentConstraint::gripPinCategory(this, shape, type);
}

bool ShapeBox::isRadiusLocked(Shape* shape) const {
    return DimensionalConstraints::isRadiusLocked(this, shape);
}

bool ShapeBox::isAngleLocked(Shape* shape) const {
    return AngleConstraint::isAngleLocked(this, shape);
}

bool ShapeBox::hasGeometricConstraint(Shape* shape, GeometricConstraintType type) const {
    return GeometricConstraints::hasGeometricConstraint(this, shape, type);
}

bool ShapeBox::hasGeometricConstraintPair(Shape* a, Shape* b, GeometricConstraintType type) const {
    return GeometricConstraints::hasGeometricConstraintPair(this, a, b, type);
}

bool ShapeBox::addHorizontal(Shape* shape) {
    return GeometricConstraints::addHorizontal(this, shape);
}

bool ShapeBox::addVertical(Shape* shape) {
    return GeometricConstraints::addVertical(this, shape);
}

bool ShapeBox::addParallel(Shape* a, Shape* b) {
    return GeometricConstraints::addParallel(this, a, b);
}

bool ShapeBox::addEqualLength(Shape* a, Shape* b, bool solveNow) {
    return GeometricConstraints::addEqualLength(this, a, b, solveNow);
}

bool ShapeBox::addEqualRadius(Shape* a, Shape* b) {
    return GeometricConstraints::addEqualRadius(this, a, b);
}

bool ShapeBox::addConcentric(Shape* a, Shape* b) {
    return GeometricConstraints::addConcentric(this, a, b);
}

bool ShapeBox::addTangent(Shape* a, Shape* b, bool solveNow) {
    return GeometricConstraints::addTangent(this, a, b, solveNow);
}

bool ShapeBox::addSymmetric(Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                            Shape* axisLine, CoincidentMasterCategory axisRef) {
    return GeometricConstraints::addSymmetric(this, a, gripA, b, gripB, axisLine, axisRef);
}

bool ShapeBox::addLength(Shape* line, double value) {
    return DimensionalConstraints::addLength(this, line, value);
}

bool ShapeBox::addEllipseAxis(Shape* ellipse, ShapeType axis, double value) {
    return DimensionalConstraints::addEllipseAxis(this, ellipse, axis, value);
}

bool ShapeBox::isEllipseAxisLocked(Shape* ellipse, ShapeType axis) const {
    return DimensionalConstraints::isEllipseAxisLocked(this, ellipse, axis);
}

bool ShapeBox::addRadius(Shape* circleShape, double value) {
    return DimensionalConstraints::addRadius(this, circleShape, value);
}

bool ShapeBox::addFixedPoint(Shape* shape, ShapeType grip, double x, double y) {
    promoteDerivedPoint(shape);
    return DimensionalConstraints::addFixedPoint(this, shape, grip, x, y);
}

bool ShapeBox::addDistance(Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                           GeometricConstraintType distType, double value,
                           CoincidentMasterCategory axisRef) {
    promoteDerivedPoint(a); promoteDerivedPoint(b);
    return DimensionalConstraints::addDistance(this, a, gripA, b, gripB, distType, value, axisRef);
}

bool ShapeBox::addAngleFromUser(Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg) {
    return AngleConstraint::addAngleFromUser(this, a, b, axisRef, valueDeg);
}

bool ShapeBox::addAngle(Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg) {
    return AngleConstraint::addAngle(this, a, b, axisRef, valueDeg);
}

bool ShapeBox::addPointOnShape(Shape* owner, ShapeType grip, Shape* target, bool solveNow) {
    promoteDerivedPoint(owner);
    return PointOnShapeConstraint::addPointOnShape(this, owner, grip, target, solveNow);
}