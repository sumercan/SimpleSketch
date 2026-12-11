//
// Created by sumercan on 30.01.2026.
//

#ifndef SIMPLE_SKETCH_SHAPEBOX_H
#define SIMPLE_SKETCH_SHAPEBOX_H

#include <vector>
#include <string>
#include <unordered_map>
#include <map>
#include <tuple>
#include <deque>
#include <functional>
#include "primitives/Shape.h"
#include "primitives/Point.h"
#include "primitives/Line.h"
#include "primitives/Arc.h"
#include "primitives/Ring.h"
#include "primitives/Ellipse.h"
#include "constraints/ConstraintTypes.h"
#include "storage/HistoryManager.h"

#include <atomic>

class ShapeBox {
public:
    ShapeBox();
    ~ShapeBox();
    std::vector<Shape*> shapes;
    std::vector<BasicShape*> points;
    std::vector<BasicShape*> bodies;

    uint size = 0;

    Point* create_point(double x, double y, float r, float g, float b, float s);
    Line* create_line(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b);
    Arc* create_arc(double cx, double cy, double sx, double sy, double ex, double ey,
                    float thickness, float r, float g, float b);
    Ring* create_ring(double x, double y, double radius, float thickness, int segments, float r, float g, float b);
    void  create_rect(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b);
    bool  create_polygon(double cx, double cy, double radius, int sides, float thickness, float r, float g, float b);
    Ellipse* create_ellipse(double cx, double cy, double rx, double ry, float thickness, int segments, float r, float g, float b);

    void reloadGPU();
    // GPU tamponlarındaki veri (şu an: nokta RENGİ) CPU tarafında değişti, ama
    // değişikliği yazacak GL çağrısı YAPILAMADI — çünkü değişiklik dokunma
    // thread'inden geldi ve orada EGL context YOK (bu kod tabanının bilinen tuzağı,
    // bkz. CONTEXT.md "GL context dışı çağrı"). GLESRenderer::render() bunu GL
    // thread'inde görüp `reloadGPU()` çağırır ve bayrağı indirir.
    // Şu anki tek yazan: ShapeRepository::applyUserPointColor (terfi eden nokta).
    std::atomic<bool> gpuDataDirty{false};

    SelectionResult findShapeAt(float worldX, float worldY, float tolerance);
    SelectionResult findShapeNearestBody(float worldX, float worldY, float tolerance);

    std::string save();
    // Geçmişi sıfırlar, yüklenen state'i base yapar.
    //
    // `recalculate=true` ise şekiller kurulduktan SONRA, geçmiş tabanı yazılmadan
    // ÖNCE bir kez `recalculateAll()` koşar (kullanıcı isteği 2026-09-03: daha önce
    // çizilmiş bir dosya açıldığında "Yeniden Hesapla" başlangıçta bir kez çağrılsın).
    // Böylece kayıttaki geometri ile kısıtlamalar arasında birikmiş küçük sapmalar
    // dosya açılır açılmaz oturuyor — CNC için binde bir hassasiyet gerektiğinden
    // kullanıcının bunu her açılışta elle yapmasına gerek kalmıyor.
    //
    // Taban recalc'ten SONRA yazılıyor: aksi halde "Geri Al", dosyanın oturmamış
    // haline dönerdi. Varsayılan `false` — testler ve `autosave.json` ile yapılan
    // hata repro'ları kaydedilen HAM durumu görmeye devam etsin diye (bkz.
    // feedback_debugging_approach: cihazdan çekilen sahne testte olduğu gibi yüklenir).
    bool load(const std::string& data, bool recalculate = false);
    void clear();
    void deleteSelected();
    void toggleConstructionSelected();
    // Yardımcı (construction) geometrinin GÖRÜNÜRLÜĞÜNÜ açar/kapatır. Yalnızca
    // görünüm: çözücü, kısıtlamalar ve kayıt biçimi ETKİLENMEZ (bkz.
    // Shape::showConstruction). Gizlenen bir şeklin seçimi de temizlenir.
    void setShowConstruction(bool show);
    bool isShowConstruction() const { return Shape::showConstruction; }
    void selectInBox(float minX, float minY, float maxX, float maxY);
    void translateSelectedBy(double dx, double dy); // yalnızca GL thread'inden çağrılmalı
    void clearAllSelections();
    void clearSelectionsExcept(Shape* keep);
    bool isDerivedIntersectionPoint(Shape* shape) const;
    // Türetilmiş bir kesişim noktasını normal kullanıcı Nokta'sına TERFİ ettirir
    // (bkz. ShapeRepository::promoteDerivedPoint). Kısıtlama ekleyen cephe metodları
    // başarılı eklemeden sonra kendileri çağırır — dışarıdan ayrıca çağırmak gerekmez.
    bool promoteDerivedPoint(Shape* shape);
    bool hasAnyConstraintReferencing(Shape* shape) const;
    // Özellikler paneli: TAM OLARAK bir şekil seçiliyken koordinatlarını Türkçe,
    // çok satırlı bir metin olarak döndürür (salt-okunur — düzenleme yok, bkz.
    // CONTEXT.md "Özellikler paneli"). Sıfır ya da birden fazla şekil seçiliyse
    // (ya da yalnızca eksen/orijin seçiliyse) boş string döner — UI bunu "paneli
    // gizle" sinyali olarak okur (consumeConstraintWarning ile aynı boş-string kalıbı).
    std::string getSelectedShapeInfo() const;

    void pushState();
    void undo();
    void redo();

    // ── Düzenleme araçları ───────────────────────────────────────────────────
    bool trimAt(Shape* target, double worldX, double worldY);
    bool extendAt(Shape* target, double worldX, double worldY);
    void releaseConstraintsForEndpointMove(Shape* target, ShapeType movedGrip);
    bool filletAt(Shape* shapeA, double touchAX, double touchAY,
                  Shape* shapeB, double touchBX, double touchBY, double radius);
    bool chamferAt(Shape* shapeA, double touchAX, double touchAY,
                   Shape* shapeB, double touchBX, double touchBY, double distance);
    bool offsetAt(Shape* target, double touchX, double touchY, double distance);
    // Yuvarlat/Pah sahneyi TUTARSIZ bıraktıysa işlem öncesine geri yüklendi (şekil işaretçileri DEĞİŞTİ):
    // renderer bayrağı okuyup onSceneReplaced çağırır. Bkz. runCornerToolGuarded.
    bool consumeSceneRestored() { const bool r = sceneRestored_; sceneRestored_ = false; return r; }
    bool mirrorAt(Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef);
    bool mirrorProfileAt(Shape* target, Shape* axisLine, CoincidentMasterCategory axisRef);
    bool arrayAt(Shape* target, double dx, double dy, int count);
    // count: TOPLAM örnek (orijinal dahil); kopyalar orijinale kısıtlarla bağlı (RotateTool).
    bool rotateAt(Shape* target, double pivotX, double pivotY, double stepDeg, int count = 2);
    bool scaleAt(Shape* target, double pivotX, double pivotY, double factor);
    bool scaleProfileInPlace(Shape* target, double pivotX, double pivotY, double factor);

    // ── Kesişim yönetimi ─────────────────────────────────────────────────────
    void addIntersection(Shape* shapeA, Shape* shapeB, bool keepEmptyRecord = false);
    void removeIntersectionsOf(Shape* shape);
    void recalcIntersectionsOf(Shape* shape);
    void clearIntersectionPointsOf(Shape* shape);

    std::vector<IntersectionRecord> intersectionRecords;

    // ── Coincident kısıtlama yönetimi ────────────────────────────────────────
    bool addCoincident(Shape* a, ShapeType aType, Shape* b, ShapeType bType);
    bool linkCoincident(Shape* a, ShapeType aType, Shape* b, ShapeType bType);
    bool addCoincidentToAxis(CoincidentMasterCategory category, Shape* slave, ShapeType slaveType);
    void removeConstraintsFor(Shape* shape);

    bool removeGeometricConstraintAt(int index);
    bool removeCoincidentGroupAt(int index);
    void enforceConstraints(Shape* movedShape, ShapeType draggedPart = NONE);
    bool enforceConstraintsStrict(Shape* movedShape, ShapeType draggedPart = NONE);
    // "Yeniden Hesapla": sahnedeki TÜM kısıtlamaları yeniden çözer. Kısıtlama
    // eklemez/kaldırmaz, hiçbir şeyi reddetmez — sürükleme sırasında birikmiş
    // artıkları temizler. Bkz. ConstraintSolver::recalculateAll.
    double recalculateAll();

    // ── Kısıtlama Listesi paneli (bkz. constraints/ConstraintList.h) ─────────
    std::string constraintListText() const;
    bool setConstraintHidden(char kind, int index, bool hidden);
    bool removeConstraintFromList(char kind, int index);
    bool selectShapesOfConstraint(char kind, int index);
    void setAllConstraintsHidden(bool hidden);

    std::vector<CoincidentGroup> coincidentGroups;
    bool getGripPosition(Shape* shape, ShapeType type, double& outX, double& outY) const;
    bool hasAxisPinnedGrip(Shape* shape) const;
    // Gövde sürüklemesinin orijin pini yüzünden engellenmesi ve eksen pinine izdüşümü
    // (ModeDispatcher::processPendingUpdates ve test düzeneği AYNI kodu çağırır; bkz. CoincidentConstraint).
    bool isBodyDragBlockedByPin(Shape* shape, ShapeType part) const;
    void projectBodyDragOntoPinnedAxis(Shape* shape, ShapeType part);
    std::vector<std::pair<double,double>> getAllGripPositions(Shape* exclude = nullptr) const;

    // ── Geometrik kısıtlamalar ────────────────────────────────────────────────
    std::vector<GeometricConstraint> geometricConstraints;
    bool addHorizontal(Shape* shape);
    bool addVertical(Shape* shape);
    bool addParallel(Shape* a, Shape* b);
    bool addEqualLength(Shape* a, Shape* b, bool solveNow = true);
    bool addEqualRadius(Shape* a, Shape* b);
    bool addConcentric(Shape* a, Shape* b);
    bool addTangent(Shape* a, Shape* b, bool solveNow = true);
    // İki grip'i bir eksene göre simetrik yapar (eksen: Line ya da CMC_AXIS_X/Y).
    bool addSymmetric(Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                      Shape* axisLine, CoincidentMasterCategory axisRef);
    bool addLength(Shape* line, double value);
    bool addRadius(Shape* circleShape, double value);
    bool addEllipseAxis(Shape* ellipse, ShapeType axis, double value);
    bool isEllipseAxisLocked(Shape* ellipse, ShapeType axis) const;
    bool addFixedPoint(Shape* shape, ShapeType grip, double x, double y);
    // axisRef: b == nullptr iken CMC_GRIP/CMC_ORIGIN = orijine mesafe,
    // CMC_AXIS_X / CMC_AXIS_Y = o eksene (dik) mesafe.
    bool addDistance(Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                      GeometricConstraintType distType, double value,
                      CoincidentMasterCategory axisRef = CMC_GRIP);
    bool addAngle(Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg);
    bool addAngleFromUser(Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg);
    bool addPointOnShape(Shape* owner, ShapeType grip, Shape* target, bool solveNow = true);

    bool isRadiusLocked(Shape* shape) const;
    bool isAngleLocked(Shape* shape) const;
    CoincidentMasterCategory gripPinCategory(Shape* shape, ShapeType type) const;
    bool hasGeometricConstraint(Shape* shape, GeometricConstraintType type) const;
    bool hasGeometricConstraintPair(Shape* a, Shape* b, GeometricConstraintType type) const;

    std::string consumeConstraintWarning();
    void reportConstraintConflict(const std::string& msg) { pendingConstraintWarning = msg; }
    bool hasPendingConstraintWarning() const { return !pendingConstraintWarning.empty(); }

    int findGroupFor(Shape* shape, ShapeType type) const;

    std::string pendingConstraintWarning;
    // Üst üste duran uçlar arasında seçim bilgisi ("Daire 2 (merkez) · 2/2"): uyarı DEĞİL — consumeConstraintWarning
    // onu döndürmez (testler uyarı sayar); arayüze GLESRenderer::consumeConstraintWarning uyarı yoksa bunu verir.
    std::string pendingPickInfo;

    // İKİ KATMANLI SÜRÜKLEMENİN DAL HAFIZASI (bkz. DragSolver::kWBranch); yalnız DragSolver okur/yazar.
    // dragBranchMemory: kanal başına {izleyen çapa, son kabul edilen değer}. Kanalın canlı değeri "son
    // değer"den farklıysa (başka bir işlem değiştirdi) kayıt yok sayılır — şekil silme / geri alma için
    // ayrıca temizlik gerekmez. dragRankBaseline: (sürüklenen, grip, bilinmeyen sayısı, kanal sayısı) →
    // {görülen en küçük bağımlı sert satır sayısı (fazlalık kısıtların kalıcı payı; ilk karesi kıvrımdaysa yoklama,
    // bkz. DragSolver::kRankProbeRatio), son kare kıvrımda mıydı}.
    std::map<std::pair<Shape*, int>, std::pair<double, double>> dragBranchMemory;
    std::map<std::tuple<Shape*, int, size_t, size_t>, std::pair<int, bool>> dragRankBaseline;   // {taban, son kare kıvrımda mı}
    // SÜRÜKLENEN ŞEKLİN SON KABUL EDİLEN KANALLARI (Aşama B, 2026-11-16; yalnız DragSolver). Çağıran grip'i parmağa
    // çözücüden ÖNCE taşıdığı için kare başı anlık görüntüsünde sürüklenen şeklin önceki (geçerli) değeri yok; 2. fazın
    // geçerli başlangıç noktası (kare başı) bu kayıtla kurulur. Kayıt yalnız aynı şekil + grip ve geri kalan alt-grafın
    // kanalları dragBranchMemory'deki son değerlerle eşleşiyorsa (araya başka işlem girmemiş) kullanılır.
    struct DragLastAccepted { const Shape* shape = nullptr; int part = -1; std::vector<double> channels; };
    DragLastAccepted dragLastAccepted;
    // SÜREKLİLİK BEKÇİSİ DENEMESİ (DragSolver, SS_CONTGUARD): önceki karenin parmak hedefi (sürüklenen şeklin kanal sırasıyla).
    std::vector<double> dragPrevFinger;
    // KAZARA BİRLEŞME BEKÇİSİNİN KAYITLARI (2026-11-17, 53. teknik resim; yalnız DragSolver, bkz. DragSolver::kCoalesceRatio).
    // dragAcceptedHistory: bu sürüklemede son kabul edilen karelerin alt-graf kanalları (en çok kCoalesceHistory). Anahtardaki
    // Shape* yalnız KARŞILAŞTIRILIR / aranır, asla izlenmez (silinmiş şekil). dragOpenSnapshot: bağsız iki nokta birleştiği
    // ANDA o çiftin en son AYRIK olduğu kabul edilmiş kare (çift + kanallar); birleşik karelerde güncellenmez, çift yeniden
    // ayrılınca düşer. İkisi de sürükleme başında (beginBodyDragGrab) ve araya başka işlem girince (kare başı son kayıtla
    // eşleşmiyor) temizlenir.
    using DragChannelMap = std::map<std::pair<Shape*, int>, double>;
    std::deque<DragChannelMap> dragAcceptedHistory;
    struct DragOpenSnapshot { bool valid = false; const Shape* sa = nullptr; int pa = 0; const Shape* sb = nullptr; int pb = 0; DragChannelMap ch; };
    DragOpenSnapshot dragOpenSnapshot;

    // ÇÖKME BARİYERİNİN İŞLEM REFERANSI (bkz. ConstraintSolver::CollapseRefScope). Bir
    // kullanıcı işlemi (kısıtlama/ölçü ekleme, yeniden hesaplama) sürerken her çizginin
    // işlem BAŞINDAKİ boyu; nullptr iken bariyer o geçişin başındaki canlı boyu kullanır.
    std::unordered_map<const Shape*, double>* collapseRefLen = nullptr;
    // Pah GEVŞETMESİ (DimensionalConstraints::retryWithChamfersRelaxed): doluyken bu pah kenarlarının
    // boy + açı kısıtları yerine "iki kesme ucu, bacak doğrularının kesişiminden d uzakta" satırları
    // çözülür (pah kenarı → kesme mesafesi d). Yalnız reddedilmiş bir ölçü düzenlemesinin ikinci denemesinde.
    std::unordered_map<const Shape*, double>* chamferCutRelax = nullptr;
    // ÖLÇÜDE ORTA NOKTA (K2, kullanıcı kararı 2026-11-29: "ortadan simetrik"). Doluyken iki grip'in orta noktası (x, y)'de
    // tutulur — SERT iki satır. Yalnız ölçü ekleme/düzenlemenin ilk denemesinde (bkz. DimensionalConstraints.cpp solveWithMidpointPinned).
    struct DimensionMidpointPin { Shape* a; ShapeType ga; Shape* b; ShapeType gb; double x, y; };
    const DimensionMidpointPin* dimensionMidpointPin = nullptr;
    // ÇİZGİ DOĞRULTUSU (2026-11-29, Yatay/Dikey adımlı yaklaşma): doluyken `line`ın doğrultusu (cos, sin) ile çakışır — SERT tek
    // satır (doğrultu × hedef = 0; θ ile θ+180° aynı, dal sürekliliğini küçük adımlar korur). Açı kısıtının tersine uca bağlı değil.
    struct LineDirectionPin { Shape* line; double c, s; };
    const LineDirectionPin* lineDirectionPin = nullptr;

    // Sürükleme oturumu izleme — YALNIZCA ConstraintSolver'daki "rijit kaydırma"
    // hazırlığı kullanır (bkz. prepareDraggedGrip). Bir kareden diğerine parmağın
    // ne kadar kaydığını bilmek için gerekli; kalıcı belge durumunun parçası DEĞİL
    // (kaydedilmez/yüklenmez).
    Shape*    dragTrackShape = nullptr;
    ShapeType dragTrackPart  = NONE;
    float     dragTrackX = 0.0f, dragTrackY = 0.0f;
    bool      dragTrackValid = false;

    // GÖVDE sürüklemesinde parmağın bu karedeki HAM konumu: ModeDispatcher (ve test düzeneği) enforceConstraintsStrict'ten
    // hemen önce yazar, enforceConstraintsStrict okur ve geçersiz kılar. Orijine çivili çizginin gövdeden sürüklenmesi
    // için (50. teknik resim, 2026-11-16 — bkz. ConstraintSolver.cpp, rotateOriginPinnedBodyDrag). Kaydedilmez.
    bool   bodyDragFingerValid = false;
    double bodyDragFingerX = 0.0, bodyDragFingerY = 0.0;
    // Çizgi gövde sürüklemesinin oturum durumu (bkz. ConstraintSolver.cpp, retranslateBodyDrag / rotateOriginPinnedBodyDrag):
    // sürüklemenin ilk karesinde ölçülen boy ve TUTULAN NOKTA (çizgi çerçevesinde s: baştan uca oran, h: dik uzaklık).
    // Sürükleme başında (InputHandler ACTION_DOWN, test düzeneğinde deviceDragBegin) geçersiz kılınır. Kaydedilmez.
    bool   bodyDragPrevValid = false;
    const Shape* bodyDragPrevShape = nullptr;
    int    bodyDragPrevPart = -1;
    double bodyDragLen0 = 0.0, bodyDragGrabS = 0.0, bodyDragGrabH = 0.0;
    // Tutulan nokta DOKUNUŞ ANINDA (InputHandler ACTION_DOWN; test düzeneğinde deviceDragBegin) çizginin başlangıç pozundan
    // ölçülür (2026-11-17). İlk karede ölçmek yanlıştı: çağıran o karede çizgiyi eksene geri izdüşürmüş olabiliyor
    // (projectBodyDragOntoPinnedAxis), parmak çizginin yanında kalıyordu (ölçüldü: başı Y eksenine çivili krank, h −0.5,
    // s 0.44 yerine 0.5 → 2. faz hedefi 4.3° saptı). Line + BODY_LINE değilse yalnız ön ayarı siler.
    bool   bodyDragGrabPreset = false;
    const Shape* bodyDragGrabPresetShape = nullptr;
    void beginBodyDragGrab(Shape* s, ShapeType part, double fx, double fy);

    // PointOnShape'in HEDEFİ olan bir şekil (ör. çokgenin çevrel dairesi) gövdesinden
    // ya da merkezinden sürüklendiğinde, ona bağlı şekilleri RİJİT götürebilmek için
    // hedefin kare-kare konumunu izler. dragTrack* alanlarından AYRI tutulur: onlar
    // sürüklenen grip'in SAHİBİ tarafını izliyor, bu ise HEDEF tarafını — ikisi farklı
    // şekiller olabilir. Bkz. ConstraintSolver::rigidShiftPointOnShapeFollowers.
    Shape*    hostTrackShape = nullptr;
    ShapeType hostTrackPart  = NONE;
    float     hostTrackX = 0.0f, hostTrackY = 0.0f;
    bool      hostTrackValid = false;

    // ── Undo/Redo geçmişi (mantık: storage/HistoryManager) ───────────────────
    HistoryState history;

private:
    bool sceneRestored_ = false;
    // İşlem öncesi kayda (save()) ve geçmişe geri dön, msg'yi bildir (Yuvarlat/Pah/Uzat kapıları).
    void restoreSceneFrom(const std::string& before, const HistoryState& historyBefore, std::string msg);
    template <class Op> bool runCornerToolGuarded(Shape* shapeA, Shape* shapeB, const std::string& conflictMsg, Op op);
    // Yalnız testler (ShapeBoxTestHook): kapıyı YAPAY bir işlemle doğrudan dener — gerçek araçlar kökleri düzeltildiği
    // için kapıyı artık tetiklemiyor, ama kapı güvenlik ağı olarak kalıyor (2026-11-27, docs/history/h6 açık 3a).
    friend struct ShapeBoxTestHook;
    bool runCornerToolGuardedFn(Shape* shapeA, Shape* shapeB, const std::string& conflictMsg, const std::function<bool()>& op);
};

#endif //SIMPLE_SKETCH_SHAPEBOX_H
