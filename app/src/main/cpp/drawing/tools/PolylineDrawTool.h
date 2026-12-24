#ifndef SIMPLE_SKETCH_POLYLINEDRAWTOOL_H
#define SIMPLE_SKETCH_POLYLINEDRAWTOOL_H

#include "IDrawTool.h"
#include <glm/glm.hpp>
#include "../../primitives/Line.h"

// Bağlı çizgi zinciri: her sürükleme bir segment ekler, bir sonraki segmentin
// başlangıcı ÖNCEKİNİN bitişine sabittir (linkCoincident, RectDrawTool'daki
// "Line + Coincident" deseninin çok-parçalı hâli). Kısa bir sürükleme (dokunma
// gibi) zinciri BİTİRİR — mevcut segmentler kalır, yeni bir tane eklenmez.
class PolylineDrawTool : public IDrawTool {
public:
    PolylineDrawTool();
    ~PolylineDrawTool() override;

    void onTouch(int action, double worldX, double worldY,
                 float thickness, double zoomLevel,
                 SnapManager& snapManager,
                 const std::vector<std::pair<double,double>>& snapGrips,
                 SnapManager::SnapResult& outSnapResult) override;

    void cancel() override;
    // cancel()'ın AKSİNE zinciri de bitirir: lastLine Geri Al sonrası silinmiş bir
    // segmenti gösterirdi ve bir sonraki segment ona bağlanırken çökerdi (ASan ile
    // ölçüldü, 2026-10-07).
    void onSceneReplaced() override;
    void drawPreview(GLuint shaderProgram, ShapeBox* box) override;
    void resetPreview() override;
    bool hasPendingCreate() const override { return pendingCreate; }
    bool holdsState() const override { return pendingCreate || isActive || isDrawing; }
    bool chainActive() const { return isActive; }
    int placedPoints() const override { return isActive || isDrawing ? 1 : 0; }
    glm::dvec2 lastPlaced() const override { return chainStart; }
    void restartStep() override { currentWorldPos = chainStart; }
    bool segmentOpen() const { return isDrawing; }
    // Parmak modu: kalkış zinciri bitirsin mi (-1: parmağın yolundan anla, kalem modu). Kısa parça da çizilebilsin diye
    // karar çağıranda.
    void setEndsChain(int v) { endsChain = v; }

private:
    Basic_Line* previewLine = nullptr;
    bool isDrawing = false;
    bool hasPreview = false;
    bool pendingCreate = false;
    bool isActive = false;   // en az bir segment zincire eklendi mi

    Line* lastLine = nullptr; // önceki segment — yeni segmenti buna coincident bağlamak için

    // KAPANIŞ (2026-11-04, DIN rayı kesiti çizilirken bulundu): zincir BAŞLADIĞI noktada
    // bitirilince son segmentin ucu ilk segmentin başlangıcına snap ile tam oturuyordu ama
    // çakışık kısıtı KURULMUYORDU — 12 kenarlı kapalı profilde 11 çakışıklık vardı, köşe
    // ilk ölçüde/sürüklemede açılırdı. Uç zincirin başlangıcıyla TAM çakışıyorsa (snap
    // oraya oturttuysa; en az iki segmentten sonra) oraya KAYNAKLANIR ve zincir biter.
    Line* firstLine = nullptr;          // zincirin ilk segmenti (START'ı = zincir başlangıcı)
    int endsChain = -1;
    int segmentCount = 0;               // zincirdeki segment sayısı
    bool pendingClose = false;          // yeni segment zinciri kapatıyor

    glm::dvec2 chainStart{0.0, 0.0};    // bu segmentin sabit başlangıcı (önceki ucun konumu)
    glm::dvec2 currentWorldPos{0.0, 0.0};
    glm::dvec2 downWorldPos{0.0, 0.0};  // parmağın bastığı yer (dokunma tespiti için)
    // Dokunma yarıçapı, zoom 1'deki dünya birimi cinsinden (kTapRadius/zoom). WORLD_SIZE=200
    // kısa kenara sığdığından 4 birim 1080px'lik ekranda ~22px — Android'in touch
    // slop'u (8dp) kadar; kısa ama kasıtlı bir segment yanlışlıkla "bitir" sayılmasın.
    static constexpr double kTapRadius = 4.0;
    double pendingStartX = 0.0, pendingStartY = 0.0;
    double pendingEndX = 0.0, pendingEndY = 0.0;
    float pendingThickness = 1.0f;
    float previewThickness = 1.0f;
};

#endif // SIMPLE_SKETCH_POLYLINEDRAWTOOL_H
