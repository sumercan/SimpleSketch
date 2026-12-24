#ifndef SIMPLE_SKETCH_INPUTHANDLER_H
#define SIMPLE_SKETCH_INPUTHANDLER_H

#include <glm/glm.hpp>
#include <functional>
#include "../ShapeBox.h"
#include "../primitives/Shape.h"
#include "../primitives/Line.h"
#include "../primitives/Arc.h"
#include "../primitives/Ring.h"

struct PendingUpdate {
    Shape* shape;
    ShapeType part;
    float x, y;
    bool active = false;
};

class InputHandler {
public:
    InputHandler(ShapeBox* box);

    void handlePan(int action, float x, float y,
                   float screenWidth, float screenHeight,
                   float viewWidth, float viewHeight,
                   float zoomLevel, glm::vec2& cameraPos,
                   std::function<void()> updateViewMatrix);

    void handleZoom(float focalX, float focalY, float scaleFactor,
                    float screenWidth, float screenHeight,
                    float viewWidth, float viewHeight,
                    float& zoomLevel, glm::vec2& cameraPos,
                    std::function<void()> updateViewMatrix);

    // multiDragPending/DX/DY: ≥2 şekil seçiliyken bir gövdeden tutup sürüklerken
    // BİRİKTİRİLEN delta — asıl öteleme (GL çağrısı gerektirir) burada YAPILMAZ, GL
    // thread'inde (ModeDispatcher::processPendingUpdates) uygulanır. Bkz. CONTEXT.md
    // "Kutu Seçimi" — ilk turda bu ayrım atlanmıştı, dokunma thread'inde doğrudan GL
    // çağrısı GPU durumunu bozuyordu.
    // `zoomLevel`: seçim toleransı EKRANDA sabit kalsın diye (bkz. selectTolerance).
    void handleMove(int action, float worldX, float worldY, float zoomLevel,
                    PendingUpdate& nextUpdate,
                    bool& multiDragPending, float& multiDragDX, float& multiDragDY);

    // İkinci bir parmak indiğinde (pinch-zoom başlangıcı) yarım kalmış tek-parmak
    // taşıma/kaydırma jestini iptal eder — sonraki (o parmağa ait) POINTER_UP/UP
    // olayı bunu yanlışlıkla "bırakma" sanıp yanlış konuma taşımasın diye.
    void beginSelectedDrag(const SelectionResult& sel, float worldX, float worldY, float zoomLevel);

    void cancel();

    double dragOffsetX = 0, dragOffsetY = 0;
    // Türetilmiş (kesişim/teğetlik) noktalar SEÇİLEBİLİR ama SÜRÜKLENEMEZ: konumları
    // hesaplanmış bir SONUÇtur. ACTION_DOWN'da kurulur, ACTION_MOVE'da okunur.
    bool dragBlocked = false;
    SelectionResult activeSelection;
    Shape* lastMovedShape = nullptr;

    // ÜST ÜSTE DURAN UÇLAR — SEÇ MODUNDA DÖNGÜ (2026-11-17, kullanıcı kararı "akıllı tercih + tekrar dokunma"):
    // aynı noktada birden çok uç varken o noktaya parmak kaldırılarak yapılan DOKUNUŞ (sürüklemesiz) sıradaki uca geçer;
    // sonraki basış (dokunuş ya da sürükleme) aynı noktadaysa en son seçilen uçla başlar. Başka yere dokunmak ya da
    // sürüklemek döngüyü sıfırlar. Bkz. ShapeRepository::gripsAtSamePoint.
    bool   pickCycleValid = false;
    float  pickCycleX = 0, pickCycleY = 0;
    Shape* pickCycleShape = nullptr;
    ShapeType pickCyclePart = ShapeType::NONE;
    bool   fromHandle = false;     // TAŞI tutamağından: dokunuş üst üste uçlarda sıradakine geçmez
    bool   downSticky = false, downMoved = false;
    float  downX = 0, downY = 0, downTol = 0;

    // Çoklu seçim taşıması: ≥2 şekil seçiliyken bunlardan birinin GÖVDESİNE dokunulursa
    // hepsi AYNI delta kadar (çözücü hiç çağrılmadan, Array/Offset kopyalarıyla aynı
    // "saf geometri" ilkesiyle) birlikte ötelenir. Tek şekil seçiliyken bu yola hiç
    // girilmez, mevcut solver-tabanlı tek-şekil sürüklemesi DEĞİŞMEDEN çalışır.
    bool multiDragActive = false;
    glm::vec2 multiDragLastPos{0.f, 0.f};

    // 0.1 → 0.01: 0.1'de dikey ekrana yalnızca ~2000 birim sığıyordu; 3000×1500 mm'lik
    // bir sac (CNC'de olağan) bütünüyle görülemiyor, "Ekrana Sığdır" sınırda takılıyordu
    // (emülatörde görüldü). Ekrana bakan ölçüler X/zoomLevel ile sabit, ızgara aralığı
    // computeGridSpacing ile uyarlanıyor — düşük zoom'da büyüyen bir şey yok.
    const float MIN_ZOOM = 0.01f;
    // 10 → 50 (kullanıcı isteği 2026-09-03: "yakınlaştırma seviyesini biraz daha
    // artırabilir miyiz"). WORLD_SIZE=200 olduğundan ekranın kısa kenarına sığan
    // dünya genişliği zoom 10'da 20 birim, zoom 50'de 4 birimdir — küçük yuvarlatma
    // ve teğet noktalarına nişan alabilmek için gereken çözünürlük bu.
    //
    // NEDEN GÜVENLİ: ekrana bakan her ölçü zaten `X / zoomLevel` konvansiyonuyla
    // ekranda sabit tutuluyor (seçim toleransı, kısıtlama ikonları, ızgara aralığı),
    // çizgi kalınlığı vertex.glsl'de zoom'a bölünüyor, nokta boyutu zoom'dan
    // bağımsız. Float hassasiyeti de sorun değil: 500 birim uzaklıktaki bir
    // koordinatın mutlak hatası ~3e-5 birim, zoom 50'de 0.01 pikselin altında.
    const float MAX_ZOOM = 50.0f;

    bool panning() const { return isPanning; }
    bool draggingMany() const { return multiDragActive; }

private:
    void beginDrag(float worldX, float worldY, const std::vector<Shape*>& selectedBefore);
    ShapeBox* box;
    bool isPanning = false;
    glm::vec2 lastTouchPos;
    // SELECT modunun seçim toleransı — ZOOM'A BÖLÜNEREK kullanılır, yani "zoom=1'deki
    // dünya birimi" cinsindendir ve ekranda SABİT bir yarıçapa karşılık gelir.
    //
    // NEDEN (kullanıcı bildirimi, 2026-09-02): *"çizdiğim şekli iyice yaklaştırdığımda
    // ekrana tıkladığım nokta tam olarak seçmek istediğim şeklin üzerinde olmuyor;
    // sanki yakınlaştırma faktörü ile dokunulan koordinat arasında garip bir ilişki
    // var."* Bu değer, uygulamadaki TEK zoom'a bölünmeyen hit-test toleransıydı
    // (ModeDispatcher'daki dokuz kullanımın hepsi `5.0f / zoomLevel`). Sabit DÜNYA
    // toleransının ekrandaki karşılığı zoom'la BÜYÜR: WORLD_SIZE=200 ve 1080 piksel
    // genişlikte 3.0 birim, zoom=1'de ~16 piksel ama zoom=10'da ~162 pikseldir —
    // parmağın 4 katı. Kullanıcı şeklin üzerine dokunsa bile o yarıçapa giren BAŞKA
    // bir şekil kazanabiliyordu.
    //
    // Değer 5.0: ModeDispatcher'ın 2026-09-01'de yerleştiği sayı (zoom=1'de ~27 piksel,
    // her zoom'da aynı). Toleransı 3.0'dan 5.0'a çıkarmak, findShapeAt artık EN YAKIN
    // adayı seçtiği için güvenli — aynı gerekçeyle orada da birlikte yapılmıştı.
    float selectTolerance = 5.0f;
};

#endif