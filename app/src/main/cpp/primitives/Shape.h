#ifndef SIMPLE_SKETCH_SHAPE_H
#define SIMPLE_SKETCH_SHAPE_H


#include <cmath>
#include <GLES3/gl3.h>
#include <vector>
#include <mutex>
#include "json.hpp"

using json = nlohmann::json;

class Shape;
class BasicShape;

enum ShapeType{
    BODY_POINT,
    BODY_LINE,
    BODY_ARC,
    BODY_RING,
    START_POINT,
    END_POINT,
    CENTER_POINT_ARC,
    CENTER_POINT_RING,
    BODY_ELLIPSE,
    CENTER_POINT_ELLIPSE,
    RX_POINT,   // yatay yarı-eksen ucu (cx+rx, cy) — sadece rx'i değiştirir
    RY_POINT,   // dikey yarı-eksen ucu (cx, cy+ry) — sadece ry'yi değiştirir
    NONE
};

enum ShapeCategory { CAT_POINT, CAT_LINE, CAT_ARC, CAT_RING, CAT_ELLIPSE };

struct IntersectionData {
    ShapeCategory category;
    union {
        struct { double x1, y1, x2, y2; }                        line;
        struct { double cx, cy, radius, startAngle, sweepAngle; } arc;
        struct { double cx, cy, radius; }                         ring;
        struct { double x, y; }                                   point;
        struct { double cx, cy, rx, ry; }                         ellipse;
    };
};

enum DrawShape {
    SHAPE_POINT = 0,
    SHAPE_LINE = 1,
    SHAPE_ARC = 2,
    SHAPE_RING = 3,
    SHAPE_RECT = 4,
    SHAPE_POLYLINE = 5,
    SHAPE_POLYGON = 6,
    SHAPE_ELLIPSE = 7
};

enum Action {
    ACTION_DOWN = 0,
    ACTION_UP = 1,
    ACTION_MOVE = 2
};

struct SelectionResult {
    BasicShape* bShape = nullptr;
    ShapeType part = ShapeType::NONE;
};

class BasicShape {
protected:
    GLuint VAO=0, VBO=0;
    // GL NESNELERİNİN YAŞAM DÖNGÜSÜ (2026-11-17, telefonda çökme: sürüklemede GLThread SIGABRT, scudo::reportMapError ←
    // glBindVertexArray ← Basic_Line::initGPU ← commitConstraintSystem). initGPU eskiden `VAO = 0; VBO = 0;` ile başlayıp
    // YENİ nesne üretiyor, eskisini silmiyordu; setupGPU = initGPU ve kabul edilen her sürükleme karesi alt-grafın her şekli
    // için setupGPU çağırıyor → kare başına şekil başına 2–4 VAO + VBO sızıyordu (ölçüldü, emülatör: tek sürüklemede 800
    // Basic_Line VAO'su üretildi, hiçbiri silinmedi, id 9840 → 15798; Native Heap 17.6 → 24.1 MB). Artık initGPU ve clearGPU
    // önce releaseGPU ile eskisini siler (ölçüldü: aynı sürüklemede canlı nesne 24'te sabit, 2800 initGPU; Native Heap
    // 17.6 → 17.8 MB). Geometri güncellemesinde VBO'yu yerinde güncellemek (glBufferData) daha ucuz olurdu ama beş
    // ilkelin initGPU'su ayrı ayrı değişirdi; sil-yeniden-üret tek kalıp ve bütün setupGPU çağrı yerlerinde doğru. GL BAĞLAMI KUŞAĞI: bağlam yeniden kurulunca (onSurfaceCreated) eski id'ler geçersizdir
    // ve yeni bağlamda BAŞKA bir nesnenin id'si olabilir — silmek tehlikeli. Bu yüzden id'ler üretildikleri kuşakla damgalanır;
    // kuşak eşleşmiyorsa id'ler silinmeden unutulur. Kuşak GLESRenderer::onSurfaceCreated'da artar (onNewGLContext).
    unsigned glGeneration = 0;
    void releaseGPU() {
        if ((VAO != 0 || VBO != 0) && glGeneration == glContextGeneration()) {
            if (VAO != 0) glDeleteVertexArrays(1, &VAO);
            if (VBO != 0) glDeleteBuffers(1, &VBO);
        }
        VAO = 0; VBO = 0; glGeneration = 0;
    }
    void stampGPU() { glGeneration = glContextGeneration(); }   // glGen* sonrasında: id'ler bu bağlamın
public:
    static unsigned& glContextGeneration() { static unsigned g = 1; return g; }
    static void onNewGLContext() { ++glContextGeneration(); }

    // EĞRİ PARÇA SAYISI ekrandaki büyüklüğe göre (2026-12-19): daire/elips sabit 64, yay en çok 90 parçaydı; r=50 mm
    // daire zoom 50'de gerçek eğriden ~16 piksel sapıyor, teğet çizgi daireye değmiyor görünüyordu. Parça sayısı draw()'da
    // (GL thread) seçilir, updateGeometry DEĞİŞTİRMEZ (arabellek boyu sabit kalsın). Dosyadaki `segments` etkilenmez.
    static float& pixelsPerUnit() { static float p = 0.0f; return p; }   // render() her karede yazar; 0 = bilinmiyor
    static constexpr double kCurveTolPx = 0.25;    // kirişin eğriden en büyük sapması (piksel)
    static constexpr int    kMaxCurveSegments = 4096;
    // minSeg'in ikiye katlarından yeterli olan en küçüğü. Küçülme gecikmeli (current / 4 yetince): sınırda gidip gelmesin.
    static int curveSegments(double radius, double sweep, int minSeg, int current) {
        if (minSeg < 1) minSeg = 1;
        const double rPx = std::fabs(radius) * pixelsPerUnit();
        int n = minSeg;
        if (std::isfinite(rPx) && rPx > kCurveTolPx) {
            const double need = std::fabs(sweep) / (2.0 * std::acos(1.0 - kCurveTolPx / rPx));
            while (n < need && n < kMaxCurveSegments) n *= 2;
        }
        return (current > n && current < n * 4) ? current : n;
    }

    bool isSelected = false;
    Shape* parent = nullptr;

    // Yıkıcı GL çağrısı YAPMAZ (herhangi bir thread'den tetiklenebilir; ör. DrawTool önizlemeleri `delete preview*` ile,
    // setDrawShape'te UI thread'inde de yok edilir). Ama GPU nesnesi hâlâ sahipliyse (clearGPU çağrılmamışsa) id'ler
    // sızmasın diye bir ERTELEME KUYRUĞUNA yazılır; GL thread'i her karede flushDeferredGPUDeletes ile siler.
    // (Ölçüldü: her çizim jestinde önizleme şekilleri 1-4 VAO + VBO sızdırıyordu.) Başka bağlamın id'leri atılır.
    struct DeferredGL { GLuint vao, vbo; unsigned gen; };
    static std::vector<DeferredGL>& deferredGL() { static std::vector<DeferredGL> v; return v; }
    static std::mutex& deferredGLMutex() { static std::mutex m; return m; }
    static void flushDeferredGPUDeletes() {   // YALNIZ GL thread'inde
        std::vector<DeferredGL> take;
        { std::lock_guard<std::mutex> g(deferredGLMutex()); take.swap(deferredGL()); }
        for (auto& d : take) {
            if (d.gen != glContextGeneration()) continue;
            if (d.vao != 0) glDeleteVertexArrays(1, &d.vao);
            if (d.vbo != 0) glDeleteBuffers(1, &d.vbo);
        }
    }
    virtual ~BasicShape() {
        if (VAO != 0 || VBO != 0) {
            std::lock_guard<std::mutex> g(deferredGLMutex());
            deferredGL().push_back({VAO, VBO, glGeneration});
        }
    }

    enum ShapeType shape_type = NONE; // Oluşturulan her şeklin ve alt şeklin bir tipi vardır

    virtual void draw(GLuint shaderID) = 0;
    virtual void setupGPU() = 0;
    virtual void clearGPU() = 0;
    virtual SelectionResult hitTest(float worldX, float worldY, float tolerance) = 0;
};

class Shape {
protected:
public:
    virtual ~Shape()= default;

    virtual void draw(GLuint shaderID) = 0;

    // Context kaybolduğunda bu çağrılacak
    // Telefon ekranının döndürülmesi gibi durumlarda GPU için gerekli bilgileri yeniden yükle
    virtual void setupGPU() = 0;
    virtual void clearGPU() = 0;
    virtual SelectionResult hitTest(float worldX, float worldY, float tolerance) = 0;
    virtual void updateFromGrip(ShapeType part, double newX, double newY,
                                double offX = 0.0, double offY = 0.0) = 0;

    virtual bool isSelected() const = 0;
    // Şeklin HANGİ parçası seçili? Seçili değilse NONE. `isSelected()` yalnızca
    // "herhangi bir parçam seçili mi" der; Özellikler paneli bundan fazlasına
    // ihtiyaç duyuyor (2026-08-30 kullanıcı isteği): bir GRIP seçiliyse yalnızca
    // o noktanın konumu gösterilir, GÖVDE seçiliyse şeklin tüm ölçüleri.
    // Birden fazla parça seçiliyse GÖVDE kazanır. Gövde ancak iki yolla işaretlenir:
    // kullanıcı gövdeye dokundu, ya da KUTU SEÇİMİ şeklin hepsini seçti (selectInBox
    // gövde + tüm grip'leri işaretler) — ikisinde de niyet "şu ŞEKİL"dir. Tek bir
    // grip'e dokunmada gövde işaretlenmez, çünkü findShapeAt seçimi yalnızca KAZANAN
    // parçaya uygular.
    virtual ShapeType selectedPart() const = 0;
    virtual void clearSelection() = 0;

    // Global kısıtlama çözücüsünün DOF/rank analizine göre güncellenir
    // (bkz. ConstraintSolver::updateFullyConstrainedFlags) — çizimde renk için kullanılır.
    bool isFullyConstrained = false;
    // Şekil oynayabiliyor ama YALNIZ yay süpürmeleri serbestken (kullanıcı 2026-12-20: merkezi orijinde, uçları iki çizgiye bağlı
    // yay; tek hareket yarıçapla süpürmenin birlikte değişmesi). Sürükleme süpürmeyi donuk tuttuğu için şekil gri olduğu hâlde
    // hiç kıpırdamıyordu. isFullyConstrained ile birlikte hesaplanır; DragSolver ve ModeDispatcher okur.
    bool dragFreesArcSweeps = false;

    // Yardımcı (construction) geometri — FreeCAD'deki gibi, çözücüye/kısıtlamalara
    // hiçbir şekilde farklı davranmaz (aynı residual/DOF muamelesi), SADECE render'da
    // mavi gösterilir (bkz. vertex.glsl uIsConstruction). Seçili şekiller üzerinde
    // "Yardımcı Yap/Kapa" menü öğesiyle aç/kapa yapılır (ShapeRepository::
    // toggleConstructionSelected).
    bool isConstruction = false;

    // Yardımcı geometri GÖRÜNÜR mü? Alt bardaki "Yardımcı Göster/Gizle" toggle'ı
    // (kullanıcı isteği 2026-09-03) bunu çevirir. Gizliyken yardımcı şekiller
    // ÇİZİLMEZ, SEÇİLEMEZ, snap hedefi OLMAZ ve kısıtlama ikonları gösterilmez —
    // ama çözücüde HİÇBİR ŞEY değişmez (görünmeyen bir referans çemberi eskizi
    // yine de kısıtlar; görünürlük bir GÖRÜNÜM ayarıdır, bir model değişikliği değil).
    //
    // NEDEN STATIC: hit-test yolunun choke point'i `Shape::hitTest`, oraya ShapeBox
    // ULAŞMIYOR (21 ayrı çağrı yerinde `(*it)->hitTest(...)` biçiminde çağrılıyor).
    // Bayrağı burada tutmak tek bir `isVisible()` kontrolüyle hepsini kapatıyor;
    // şekil başına türetilmiş bir kopya tutulsaydı isConstruction her değiştiğinde
    // (toggle, çokgen oluşturma, yükleme, undo) senkron tutulması gerekirdi.
    // Uygulamada tek bir tuval/ShapeBox var. Testler doğrudan yazıp okuyabilir.
    inline static bool showConstruction = true;

    // Bu şekil şu anda çiziliyor/seçilebiliyor mu? (bkz. showConstruction)
    bool isVisible() const { return showConstruction || !isConstruction; }

    // TÜRETİLMİŞ kesişim noktası mı? Sadece render'da kullanılır: dolu daire yerine
    // İÇİ BOŞ HALKA çizilir (bkz. fragment.glsl uIsDerivedPoint). Kullanıcıya
    // "bu nokta bir YAN ÜRÜN — seçilebilir ama SÜRÜKLENEMEZ" farkını anlatır
    // (sürükleme engeli: InputHandler::dragBlocked).
    //
    // NEDEN AYRI BİR BAYRAK: gerçeğin kaynağı `ShapeBox::isDerivedIntersectionPoint`
    // (intersectionRecords'ta arama yapar), ama `draw()` yolunda ShapeBox YOK —
    // Basic_Point yalnızca `parent`ı görür. Bu yüzden bayrak iki yerde, türetilmişlik
    // DEĞİŞTİĞİ anda güncellenir: IntersectionManager::addIntersection (true) ve
    // ShapeRepository::promoteDerivedPoint (false). İkisinin ayrışmadığı
    // `test_derived_flag_matches_intersection_records` ile teste bağlıdır.
    bool isDerivedPoint = false;

    virtual json toJson() const = 0;

    virtual IntersectionData getIntersectionData() const = 0;
    virtual void getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const = 0;
};

#endif //SIMPLE_SKETCH_SHAPE_H
