#ifndef SIMPLE_SKETCH_IDRAWTOOL_H
#define SIMPLE_SKETCH_IDRAWTOOL_H

#include <GLES3/gl3.h>
#include <vector>
#include <utility>
#include <glm/glm.hpp>
#include "../../snap/SnapManager.h"
#include "../../ShapeBox.h"

class IDrawTool {
public:
    virtual ~IDrawTool() = default;

    virtual void onTouch(int action, double worldX, double worldY,
                         float thickness, double zoomLevel,
                         SnapManager& snapManager,
                         const std::vector<std::pair<double,double>>& snapGrips,
                         SnapManager::SnapResult& outSnapResult) = 0;

    virtual void cancel() = 0;

    virtual void drawPreview(GLuint shaderProgram, ShapeBox* box) = 0;

    virtual void resetPreview() = 0;

    // Parmak kalkınca oluşturulacak şekil HENÜZ oluşturulmadı mı (oluşturma GL thread'inde, drawPreview'da). DrawingManager
    // bunu jestin kesinleşen snap hedeflerini o şekle ayırmak için okur (2026-11-18, yay aracı: kare gelmeden inen yeni
    // dokunuş hedefleri siliyordu).
    virtual bool hasPendingCreate() const { return false; }
    // Şekil BİRDEN FAZLA jestle kuruluyor ve şu an yarıda mı (yay: merkez dokunuşu yapıldı, başlangıç → bitiş jesti
    // bekleniyor). Yarıdayken yeni iniş önceki jestlerin snap hedeflerini SİLMEZ (yay merkezinin Çakışık'ı kayboluyordu).
    virtual bool continuesGesture() const { return false; }
    // Jestler arasında taşınan yarım şekil durumu var mı (oturum kaydı döndürmesi: GLESRenderer::isIdleForRecording).
    virtual bool holdsState() const { return hasPendingCreate() || continuesGesture() || placedPoints() > 0; }

    // ── Parmak modu (DrawingManager::aim): noktalar tek tek konur, aralarında parmak kalkar ──
    // Yarım şeklin konmuş nokta sayısı ve sonuncusunun yeri (çoklu çizgide son uç).
    virtual int placedPoints() const { return 0; }
    virtual glm::dvec2 lastPlaced() const { return {0.0, 0.0}; }
    // Nişan baştan alınıyor / yarıda bırakıldı: önizleme son konan noktaya toplanır, konan noktalar KALIR.
    virtual void restartStep() {}
    // Konmuş TEK noktayı (çizgi başı, daire merkezi, dikdörtgen köşesi) elle yazılan koordinata taşır.
    virtual void movePlaced(double, double) {}

    // Sahnedeki şekiller toptan yeniden kuruldu (Geri Al/İleri Al, Seçileni Sil,
    // Temizle, dosya açma): aracın tuttuğu Shape* işaretçileri artık SİLİNMİŞ
    // nesneleri gösteriyor olabilir. Varsayılan: yarım kalan sürüklemeyi bırak.
    virtual void onSceneReplaced() { cancel(); }
};

#endif // SIMPLE_SKETCH_IDRAWTOOL_H
