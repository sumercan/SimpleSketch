#ifndef SIMPLE_SKETCH_DRAWINGMANAGER_H
#define SIMPLE_SKETCH_DRAWINGMANAGER_H

#include <glm/glm.hpp>
#include <vector>
#include <utility>
#include "../ShapeBox.h"
#include "../primitives/Shape.h"
#include "../snap/SnapManager.h"
#include "../constraints/types/CoincidentConstraint.h"
#include "../storage/ShapeRepository.h"
#include "tools/PointDrawTool.h"
#include "tools/LineDrawTool.h"
#include "tools/ArcDrawTool.h"
#include "tools/RingDrawTool.h"
#include "tools/RectDrawTool.h"
#include "tools/PolylineDrawTool.h"
#include "tools/PolygonDrawTool.h"
#include "tools/EllipseDrawTool.h"

struct TouchEvent {
    int action;
    float x, y;
};

class DrawingManager {
public:
    DrawingManager(ShapeBox* box);
    ~DrawingManager() = default;

    void handleDrawTouch(int action, float worldX, float worldY, float thickness, float zoomLevel);
    // PARMAK MODU (2026-12-23, kullanıcı: çizim parmağın altında kalıyor). Artı işareti parmağın ÜSTÜNDE durur, kaydırılarak
    // nişan alınır, nokta parmak KALKINCA konur; şekil bitene dek noktalar tek tek eklenir (çizgi 2, yay 3 dokunuş).
    // (x, y) artının ucudur; parmaktan ne kadar yukarıda olduğuna ve kısa dokunuşa Kotlin karar verir (FingerAim.kt),
    // burada ve oturum kaydında yalnız sonuç vardır. Araçlar aynı iniş/hareket/kalkış yolundan sürülür.
    enum AimPhase { AIM_BEGIN = 0, AIM_MOVE = 1, AIM_PLACE = 2, AIM_ABORT = 3, AIM_TAP = 4 };   // TAP: nişansız kısa dokunuş
    void aim(int phase, float worldX, float worldY, float thickness, float zoomLevel);
    void endAimFlow() { aiming = aimFlow = false; }     // kalemle / kalem modunda dokunuldu
    int placedPoints() const { return activeTool ? activeTool->placedPoints() : 0; }
    // İkinci bir parmak indiğinde (pinch-zoom başlangıcı) yarım kalmış tek-parmak
    // çizimi TAMAMEN iptal eder — hiçbir şekil oluşturulmaz, sonraki POINTER_UP/UP
    // olayı bunu yanlışlıkla "bırakma" sanıp yarım/dejenere bir şekil eklemesin diye.
    void cancelDraw();
    // Sahne toptan yeniden kuruldu: TÜM araçlar (yalnızca etkin olan değil — araç
    // değiştirmek çoklu çizgi zincirini bitirmiyor) şekil işaretçilerini bırakır.
    void onSceneReplaced();
    // Çizim modundan çıkıldı: yarım şekil (çoklu çizgide zincir) biter, çizilmiş parçalar kalır.
    void abandonShape();
    void drawPreview(GLuint shaderProgram);
    void setDrawShape(DrawShape shape);
    void setPolygonSides(int sides);
    // Yardımcı mod (1.2.0): açıkken çizilen HER şekil yardımcı (isConstruction) doğar.
    void setConstructionMode(bool on) { constructionMode = on; }
    // Oturum kaydı döndürmesi: hiçbir araçta yarım şekil, kuyrukta dokunuş, bekleyen snap hedefi yok
    // (çoklu çizgi zinciri araç değişince de sürdüğü için TÜM araçlara bakılır).
    bool idleForRecording() const;
    // Birden çok jestlik çizimin ortasında mı: yayın merkezi kondu ya da çoklu çizgi zinciri sürüyor (alıştırma kartları sorar).
    bool sequenceActive() const { return arcTool.continuesGesture() || polylineTool.chainActive(); }
    // Çoklu çizgide jestler arasında taşınan kesinleşmiş yakalamalar (zincir bitse de bir sonraki jeste kalır): döndürülen
    // kayıt parçasının başlığına yazılır, oynatıcı geri yükler (storage/SessionRecorder DCS / DCO satırları).
    const std::vector<ShapeRepository::SnapTarget>& carriedSnaps() const { return committedSnaps; }
    bool carriedOrtho() const { return committedOrtho; }
    void restoreCarriedSnaps(std::vector<ShapeRepository::SnapTarget> v, bool ortho) { committedSnaps = std::move(v); committedOrtho = ortho; }

    // Son çizilen şeklin ölçülebilir parçaları (DrawnSizeBar): nokta, çizgi → kendisi, daire → kendisi, dikdörtgen → alt ve sol kenar.
    // Başka şekil çizilince, araç değişince ve sahne yenilenince boşalır.
    const std::vector<Shape*>& drawnParts() const { return drawn; }
    void forgetDrawn() { drawn.clear(); }
    // Parmak modunda ilk nokta kondu, ikincisi bekleniyor (çizgi, daire, dikdörtgen).
    bool firstPointPlaced() const {
        return aimFlow && placedPoints() == 1 &&
               (currentDrawShape == SHAPE_LINE || currentDrawShape == SHAPE_RING || currentDrawShape == SHAPE_RECT);
    }
    // Yeri elle yazılabilir mi: bir uca / eksene / gövdeye yapışan noktanın yeri zaten bağlıdır (kullanıcı kararı 2026-12-26).
    bool firstPointFree() const { return firstPointPlaced() && committedSnaps.empty(); }
    bool firstPointFixed() const { return firstFix.on; }
    glm::dvec2 firstPoint() const { return activeTool->lastPlaced(); }
    bool firstPointIsCenter() const { return currentDrawShape == SHAPE_RING; }
    // Noktayı taşır; şekil oluşunca o uca Sabit Nokta eklenir (aynı geri alma adımı). Yarım şekil bırakılırsa iz kalmaz.
    void fixFirstPoint(double x, double y);

    SnapManager snapManager;
    std::vector<TouchEvent> touchQueue;

private:
    ShapeBox* box;
    DrawShape currentDrawShape = SHAPE_LINE;
    bool constructionMode = false;
    std::vector<Shape*> drawn;

    PointDrawTool pointTool;
    LineDrawTool lineTool;
    ArcDrawTool arcTool;
    RingDrawTool ringTool;
    RectDrawTool rectTool;
    PolylineDrawTool polylineTool;
    PolygonDrawTool polygonTool;
    EllipseDrawTool ellipseTool;
    IDrawTool* activeTool = nullptr;

    // Snap state — her iki thread de sahne kilidi (SceneLock) altında erişir
    std::vector<std::pair<double,double>> snapGrips;
    SnapManager::SnapResult lastSnapResult;
    float lastZoomLevel = 1.0f;

    // SNAP'LE OTOMATİK KISIT (2026-11-17): snapGrips'in kimlikleri (aynı sıra), jest boyunca KESİNLEŞEN (parmak inişi /
    // kalkışı) nokta yakalamaları ve son noktanın ortho ile kesinleşip kesinleşmediği. Şekil oluşunca drawPreview
    // ShapeRepository::applySnapConstraints'i çağırır, sonra temizler. lastSnapAction: önizleme simgesi için.
    std::vector<CoincidentConstraint::GripRef> snapRefs;
    std::vector<SnapManager::SnapCurve> snapCurves;   // gövde / teğet hedefleri (2. aşama)
    std::vector<Shape*> snapCurveShapes;              // snapCurves ile aynı sıra
    std::vector<ShapeRepository::SnapTarget> committedSnaps;
    void commitSnap(const SnapManager::SnapResult& r);
    bool committedOrtho = false;
    // Parmak kalkınca araç şekli oluşturmayı bir sonraki kareye bıraktıysa (hasPendingCreate) jestin hedefleri BURAYA
    // taşınır; drawPreview oluşan şekle bunları uygular. Ayrı tutulur çünkü kare gelmeden inen yeni dokunuş
    // committedSnaps'i sıfırlar (2026-11-18, yay aracı).
    std::vector<ShapeRepository::SnapTarget> pendingSnaps;
    bool pendingOrtho = false;
    struct FirstFix { bool on = false; double x = 0.0, y = 0.0; };
    FirstFix firstFix, pendingFix;      // committedSnaps / pendingSnaps ile aynı yaşam
    void applyFirstFix(size_t firstNew);
    void clearSnapState() {
        committedSnaps.clear(); committedOrtho = false; pendingSnaps.clear(); pendingOrtho = false;
        firstFix = pendingFix = FirstFix();
    }
    int lastSnapAction = -1;
    bool previewWillBeGrip() const;

    void drawSnapIndicator(GLuint shaderProgram);

    void refreshSnapTargets();
    bool aiming = false;       // artı ekranda
    bool aimFlow = false;      // yarım şekil parmak moduyla kuruluyor: konan noktanın işareti çizilir
    double aimX = 0.0, aimY = 0.0;
    void drawAim(GLuint shaderProgram);
};

#endif
