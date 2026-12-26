#ifndef GLES_RENDERER_H
#define GLES_RENDERER_H

#include <GLES3/gl3.h>
#include <string>
#include <vector>
#include "SceneLock.h"
#include <atomic>
#include <deque>
#include <mutex>
#include <utility>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <android/asset_manager.h>
#include <android/asset_manager_jni.h>
#include "../ShapeBox.h"
#include "../input/InputHandler.h"
#include "../drawing/DrawingManager.h"


// PAN(0)/ZOOM(1)/MOVE(4) kaldırıldı: SELECT artık taşıma + kaydırmayı da kapsıyor
// (bkz. GLESRenderer::handleTouch), pinch-zoom ise moddan bağımsız her zaman aktif.
enum DrawMode {
    DRAW = 2, SELECT = 3,
    INTERSECTION = 5, COINCIDENT = 6,
    HORIZONTAL = 7, VERTICAL = 8,
    PARALLEL = 9, EQUAL_LENGTH = 10, TANGENT = 11,
    LENGTH = 12, RADIUS = 13, DISTANCE_H = 14, DISTANCE_V = 15,
    ANGLE = 16,
    // Düzenleme araçları (Faz 1) — DRAW gibi "yapışkan" modlar: boş alana dokunmak
    // moddan ÇIKARMAZ (arka arkaya birçok kırpma yapmak olağan).
    TRIM = 17,
    // Kısıtlama Silme: ekrandaki bir kısıtlama İKONUNA dokunmak o kısıtlamayı
    // kaldırır. Yapışkan mod (ıskalanan dokunuş moddan çıkarmaz).
    DELETE_CONSTRAINT = 18,
    EXTEND = 19,
    // Nokta Şekil Üzerinde: önce bir NOKTA (uç/merkez) seç, sonra bir ŞEKİL —
    // o nokta artık o şeklin üzerinde kalır (şekil boyunca serbest).
    POINT_ON_SHAPE = 20,
    FILLET = 21,         // yapışkan (Kırp/Uzat gibi bir düzenleme aracı)
    CHAMFER = 22,        // yapışkan, Yuvarlat ile aynı akış (düz kesme)
    OFFSET = 23,         // yapışkan, tek-şekil seçimi → mesafe dialogu → paralel kopya
    MIRROR = 24,         // yapışkan, iki adımlı: şekil → eksen (çizgi ya da X/Y) → anında kopya
    ARRAY = 25,          // yapışkan, iki adımlı: şekil → adım vektörü (ikinci dokunuş) → adet dialogu
    ROTATE = 26,         // yapışkan, iki adımlı: şekil → pivot noktası (ikinci dokunuş) → açı dialogu
    SCALE = 27,          // yapışkan, iki adımlı: şekil → pivot noktası (ikinci dokunuş) → katsayı dialogu
    BOX_SELECT = 28,     // boş alanda sürükle → içine giren TÜM şekiller seçilir (mevcut seçim değişir)
    EQUAL_RADIUS = 29,   // iki adım: Arc/Ring → Arc/Ring, GC_EQUAL_LENGTH'in daire karşılığı
    CONCENTRIC = 30,     // iki adım: Arc/Ring → Arc/Ring, merkezleri çakıştırır (yarıçaplar serbest)
    FIXED_POINT = 31,    // tek dokunuş: bir grip seç → X/Y dialogu → o koordinata sabitler
    // Simetri: ÜÇ adımlı — grip → grip → eksen (çizgi ya da X/Y). İki nokta o eksene
    // göre birbirinin aynadaki görüntüsü olur. Aynala'dan FARKI: bu CANLI bir
    // kısıtlamadır (kopya üretmez), sonradan biri sürüklenince öteki takip eder.
    SYMMETRIC = 32
};

class GLESRenderer {
    // Dokunma modu işleyicileri (core/ModeDispatcher) renderer'ın mod/pending
    // state'ini doğrudan okuyup yazar; bu state dışarıya açılmasın diye friend.
    friend class ModeDispatcher;
    friend struct AimTargetProbe;      // test_ui_modes.cpp: parlayan ile seçilen aynı mı

public:
    explicit GLESRenderer(AAssetManager* asset, ShapeBox* sBox);
    ~GLESRenderer();

    void onSurfaceCreated();
    void onSurfaceChanged(int width, int height);
    void render();

    void handleTouch(int action, float x, float y);
    void handleZoom(float focalX, float focalY, float scaleFactor);
    // İkinci bir parmak indiğinde (pinch-zoom başlangıcı) Kotlin tarafından çağrılır:
    // yarım kalmış tek-parmak çizim/taşıma/kaydırma jestini iptal eder — pinch'in
    // ardından gelen POINTER_UP/UP olayı bunu yanlışlıkla "bırakma" sanıp yanlış/
    // dejenere bir şekil eklemesin ya da bir şekli yanlış yere taşımasın diye.
    // Parmak modunda çizim: DrawingManager::AimPhase; (x, y) artının ekrandaki yeri. Araçlarda nişan alma da buradan (SELECT, BOX_SELECT hariç).
    void aimTouch(int phase, float x, float y);
    void dragSelection(int action, float x, float y);
    /** Seçimin ekrandaki kutusu (piksel): [0] = 1 taşınabilir | 2 silinebilir | 4 parmakla sürükleniyor; [1..4] sol, üst, sağ, alt. */
    bool getSelectionBox(double out[5]) const;
    void cancelActiveGesture();
    // İki parmakla dokunma (double-tap gibi): seçili tüm şekilleri ve eksen/orijin
    // seçimini temizler. setMode() zaten SELECT'e geçerken bunu yapıyor ama zaten
    // SELECT modundayken (en sık durum) setMode çağrılmıyor — bu yüzden ayrı bir yol.
    void deselectAll();

    void setReady(bool ready) { isReady = ready; }
    // Kamera durumu — oturum kaydı başlığı ve masaüstü oynatıcı için (storage/SessionRecorder).
    void getView(float& cx, float& cy, float& zoom) const { cx = cameraPos.x; cy = cameraPos.y; zoom = zoomLevel; }
    void setView(float cx, float cy, float zoom) { cameraPos = glm::vec2(cx, cy); zoomLevel = zoom; }
    int  getMode() const { return (int)currentMode; }
    // Oturum kaydı DÖNDÜRMESİ için (storage/SessionRecorder): renderer'da sahne JSON'una girmeyen, yarım kalmış bir akış
    // var mı? Yarım seçim adımı (Çakışık / ikili / Simetri / Dizi… ilk dokunuşu), bekleyen ya da onaylanmış diyalog,
    // GL iş parçacığına ertelenmiş işlem, süren sürükleme / kutu seçimi, eksen / orijin seçimi, üst üste uç döngüsü,
    // çizim aracının yarım şekli (çoklu çizgi zinciri, yayın merkezi). true = yeni parça buradan YENİDEN ÜRETİLEBİLİR.
    // Jestler arası taşınan ama BAŞLIĞA YAZILABİLEN durum (seçim, çoklu çizgi yakalamaları, üst üste uç döngüsü) engel değil.
    // Sahne kilidi altında çağrılır. Yeni bir çok adımlı akış alanı eklenirse BURAYA da eklenmeli.
    bool isIdleForRecording() const;
    DrawingManager* drawing() const { return drawingManager; }   // oturum kaydı: taşınan çizim yakalamaları
    InputHandler* input() const { return inputHandler; }          // oturum kaydı: üst üste uç döngüsü (pickCycle*)

    // Kamerayı, çizimin TAMAMI ekrana sığacak biçimde konumlandırır ve yakınlaştırır.
    // Kayıtlı bir proje açıldığında bir kez çağrılır (bkz. native-lib.cpp onDrawFrame,
    // kullanıcı isteği 2026-09-03: *"ilk açılışta ekrana sığacak kadar zoom in
    // yapılsa çok hoş olurdu"*). Görünür şekil yoksa HİÇBİR ŞEY yapmaz.
    void zoomToFit();
    // Tuvalin altını örten panelin (kısıt listesi) yüksekliği, piksel. Değişince görünüm yarısı kadar kayar: çizim panelin
    // üstündeki boş alanın ortasında kalır, panel kapanınca eski yerine döner. zoomToFit de bu alana sığdırır.
    void setBottomInset(float px);
    float getBottomInset() const { return bottomInset; }
    void assumeBottomInset(float px) { bottomInset = px; }   // yalnız kayıt oynatıcı: kaydırmadan başlangıç değeri
    // Açılıştaki görünüm (orijin ortada, zoom 1). Temizle'den sonra çağrılır: yoksa
    // önceki çizimin "Ekrana Sığdır" zoom'u (ör. 0.05) yeni çizimde kalıyor, ilk çizgi
    // binlerce birim çıkıyordu (emülatörde görüldü).
    void resetView();
    // Kenar cetveli için: [piksel/birim, orijin ekran x, orijin ekran y, ızgara aralığı (birim)].
    // Yüzey boyutu henüz bilinmiyorsa false. Yalnız okur.
    bool getRulerView(double out[5]) const;
    // clearSelections=false SADECE Kutu Seçimi'nin kendi-kendine SELECT'e dönüşü için var
    // (2026-08-25: setMode'un HER ZAMAN box->clearAllSelections() çağırması, kutu seçiminin
    // AZ ÖNCE seçtiği şekilleri, dönüş anında SESSİZCE siliyordu — kullanıcı "hiçbir şey
    // seçilmiyor" diye bildirdi). Diğer TÜM çağıranlar (mod butonları vb.) varsayılan
    // true ile ESKİ, kasıtlı "mod değişince seçim temizlensin" davranışını korur.
    void setMode(int mode, bool clearSelections = true);
    // Sahnedeki şekiller toptan yeniden kuruldu (Geri Al/İleri Al, Seçileni Sil,
    // Temizle, dosya açma). Araçların "ilk seçim"leri, ertelenmiş işlemler ve dialog
    // bekleyen seçimler SİLİNMİŞ Shape*'leri gösterebilir — hepsi bırakılır.
    //
    // NEDEN (2026-10-07, ASan ile ölçüldü): mod değişince bunlar setMode'da
    // sıfırlanıyordu ama menü komutları modu DEĞİŞTİRMİYOR. Çoklu çizgi ile iki
    // segment çizip Geri Al'a basıp çizmeye devam etmek SEGV veriyordu; Paralel'de bir
    // çizgi seçip Geri Al'a basmak da aynı sınıf.
    void onSceneReplaced();
    void setDrawShape(DrawShape shape);
    void setPolygonSides(int sides);
    bool getLastTouchWasMiss() const { return lastTouchWasMiss; }
    // SELECT modunda parmak GERÇEKTEN boş alana mı indi (şekil / eksen / orijin değil → görünüm kaydırma)?
    bool isTouchOnEmptyCanvas() const;
    bool isDraggingGrip() const;     // SELECT: tek bir uç / merkez / nokta tutuluyor (gövde, çoklu taşıma değil)
    void setSnapEnabled(bool enabled)   { drawingManager->snapManager.setEnabled(enabled); }
    void setSnapTypes(bool ps, bool as) { drawingManager->snapManager.setPointSnap(ps);
                                          drawingManager->snapManager.setAngleSnap(as); }
    // Tek toggle: hem ızgara ÇİZİMİ hem ızgara SNAP'i birlikte açar/kapar (Snap
    // butonunun point+angle'ı tek toggle'da birleştirdiği desenle tutarlı — ayrı
    // alt-kontroller UI'ya eklenmedi).
    void setGridEnabled(bool enabled) {
        gridEnabled = enabled;
        drawingManager->snapManager.setGridSnap(enabled);
    }
    // Ortho: çizim sırasında ikinci nokta yatay/dikey (90° adım) kilitlenir — saf
    // snap-katmanı etkisi, ayrı bir render bileşeni yok (magenta crosshair yeterli
    // görsel geri bildirim, bkz. DrawingManager::drawSnapIndicator).
    void setConstructionMode(bool on) { drawingManager->setConstructionMode(on); }
    void setOrthoEnabled(bool enabled) { drawingManager->snapManager.setOrthoMode(enabled); }
    // Kısıtlama çözücüsü çelişki tespit ettiyse mesajı döndürür (yoksa boş string).
    // sahne kilidiyle (SceneLock) korunur — GL thread dışından çağrılabilir.
    std::string consumeConstraintWarning();

    // Boyutsal kısıtlama (Uzunluk/Yarıçap/Mesafe) — seç→dialog→değer-gir akışı.
    // Hepsi sahne kilidiyle (SceneLock) korunur, UI thread'inden çağrılır.
    bool  hasPendingDimensionRequest();
    double getPendingDimensionDefaultValue();
    // Dialog başlığı: NEYİN değerinin girildiği (2026-11-06, kullanıcı isteği — aynı değerli
    // iki ölçü "Değer Gir" başlığıyla ayırt edilemiyordu).
    std::string getPendingDimensionTitle();
    // Ölçekle isteği mi? (Kotlin dialoga "Kopya oluştur" seçeneği ekler.)
    bool  isPendingScaleRequest();
    bool  isPendingRotateRequest();
    void  applyRotateValue(double angleDeg, int count, bool fullCircle);
    // Ölçekle: copy=false → bağlı profil YERİNDE (ölçülerle birlikte), true → eski kopya.
    void  applyScaleValue(double value, bool copy);
    void  applyDimensionValue(double value);
    void  cancelDimensionRequest();

    // Sabit Nokta (GC_FIXED_POINT) — Uzunluk/Yarıçap'ın TEK-değerli dialog akışından
    // BAĞIMSIZ, kendi PARALEL X/Y round-trip'i (dimensionValueToApply'ın aksine bu
    // değerler NEGATİF/SIFIR olabilir — o pipeline'daki "value > 0f" varsayımı burada
    // geçerli değil, bu yüzden paylaşılmıyor).
    bool  hasPendingFixedPointRequest();
    double getPendingFixedPointDefaultX();
    double getPendingFixedPointDefaultY();
    // Sabit Nokta dialogunun başlığı için seçilen ucun adı ("Daire 1 (merkez)", 2026-11-17).
    std::string getPendingFixedPointLabel();
    void  applyFixedPointValue(double x, double y);
    void  cancelFixedPointRequest();

    // Ölçü etiketini (Uzunluk/Yarıçap/Açı/Mesafe) basılı tutup sürükleyerek yeniden
    // konumlama + üzerine çift dokunarak değerini yeniden düzenleme. Kotlin tarafındaki
    // uzun-basma/çift-dokunuş zamanlayıcıları bu API'yi çağırır (sahne kilidi korumalı,
    // handleTouch'tan bağımsız — SELECT modunda normal dokunma akışının DIŞINDA çalışır).
    // -1 = isabet yok.
    int  hitTestDimensionAt(float screenX, float screenY);
    void beginDimensionDrag(int gcIndex);
    void updateDimensionDrag(float screenX, float screenY);
    void endDimensionDrag();
    // Çift dokunuş: mevcut değeri dimensionDefaultValue'ya yazıp dialog akışını (Kotlin'in
    // zaten poll ettiği hasPendingDimensionRequest) tetikler — applyDimensionValue() aynı
    // addXXX'i aynı şekil/grip'lerle tekrar çağırıp YERİNE günceller (bkz. addLength/addRadius/
    // addDistance/addAngle'daki "erase-then-push" deseni).
    void beginDimensionEdit(int gcIndex);

    // Çizim şeridi (Kotlin DrawnSizeBar). out[5]: tür, sonra iki kez {değer, verilmiş mi}. Tür 0 yok; 1 çizgi, 2 daire,
    // 3 dikdörtgen: AZ ÖNCE çizilen şeklin ölçüleri; 4: yarım şeklin ilk noktası (X, Y).
    void getDrawnSizes(double* out);
    // Şeritteki ölçünün şekli (box->shapes sırası; yoksa -1) ve onun değer diyaloğu (verilmişse düzenleme). Oturum kaydına SIRA
    // yazılır: şerit durumu kayıt parçaları arasında taşınmaz.
    int  drawnShapeIndex(int part);
    void beginSizeOf(int shapeIndex);
    // İlk noktanın X/Y diyaloğu; onaylanınca nokta taşınır, şekil oluşunca Sabit Nokta eklenir.
    void beginFirstPoint();

private:
    GLuint shaderProgram = 0;
    float screenWidth, screenHeight;
    float viewWidth, viewHeight;
    float worldSize;
    float zoomLevel;
    float unitsToPixels;
    float globalThickness;

    enum DrawMode currentMode;

    glm::vec2 cameraPos;
    float bottomInset = 0.0f;   // bkz. setBottomInset
    glm::mat4 viewMatrix;
    glm::mat4 modelMatrix;
    glm::mat4 projectionMatrix;

    ShapeBox* box = nullptr;
    AAssetManager* assetManager = nullptr;

    Shape* intersectionShape1 = nullptr;
    Shape* intersectionShape2 = nullptr;

    // Dokunma thread'inden GL thread'ine ertelenen işlemler (sahne kilidiyle (SceneLock) korunur)
    Shape* pendingRemoveIntersections = nullptr;
    Shape* pendingRecalcIntersections = nullptr;
    Shape* pendingIntersectionA      = nullptr;
    Shape* pendingIntersectionB      = nullptr;

    // Coincident kısıtlama — seçim state'i (dokunma thread'i)
    Shape*    coincidentFirstShape   = nullptr;
    ShapeType coincidentFirstType    = NONE;
    bool      coincidentFirstIsAxis  = false;
    CoincidentMasterCategory coincidentFirstAxisCat = CMC_GRIP;

    // Coincident kısıtlama — GL thread'ine ertelenen işlem
    Shape*    pendingCoincidentMaster     = nullptr;
    ShapeType pendingCoincidentMasterType = NONE;
    Shape*    pendingCoincidentSlave      = nullptr;
    ShapeType pendingCoincidentSlaveType  = NONE;
    CoincidentMasterCategory pendingCoincidentCategory = CMC_GRIP;

    // Geometrik kısıtlama — GL thread'ine ertelenen işlem
    Shape*                  pendingGeometricShape = nullptr;
    GeometricConstraintType pendingGeometricType  = GC_HORIZONTAL;

    // Çift-şekil kısıtlama (Paralel / Eş Uzunluk) — iki adımlı seçim
    Shape*                  pairFirstShape   = nullptr;
    Shape*                  pendingPairA     = nullptr;
    Shape*                  pendingPairB     = nullptr;
    GeometricConstraintType pendingPairType  = GC_PARALLEL;

    // Boyutsal kısıtlama — tek-şekil (Uzunluk/Yarıçap), GL thread'ine ertelenen işlem
    Shape*                  pendingDimensionShape = nullptr;
    GeometricConstraintType pendingDimensionType  = GC_LENGTH;
    ShapeType               pendingDimensionGrip  = NONE;   // elips: RX_POINT / RY_POINT

    // Simetri — ÜÇ adımlı seçim (grip → grip → eksen). İlk iki grip dokunma
    // thread'inde biriktirilir; eksen seçilince tamamı GL thread'ine ertelenir.
    // Eksen bir Line ise pendingSymAxisLine dolu, X/Y eksenine dokunulduysa
    // nullptr + pendingSymAxisRef (Aynala'daki aynı desen).
    Shape*    symFirstShape   = nullptr;
    ShapeType symFirstGrip    = NONE;
    Shape*    symSecondShape  = nullptr;
    ShapeType symSecondGrip   = NONE;
    Shape*    pendingSymA     = nullptr;
    ShapeType pendingSymGripA = NONE;
    Shape*    pendingSymB     = nullptr;
    ShapeType pendingSymGripB = NONE;
    Shape*    pendingSymAxisLine = nullptr;
    CoincidentMasterCategory pendingSymAxisRef = CMC_GRIP;

    // Sabit Nokta — tek dokunuşlu grip seçimi, GL thread'ine ertelenen işlem
    // (dokunma thread'i yazar, render() mevcut konumu okuyup X/Y dialogunu tetikler).
    Shape*    pendingFixedPointShape = nullptr;
    ShapeType pendingFixedPointGrip  = NONE;

    // Boyutsal kısıtlama — grip-çifti (Mesafe H/V/Direct), iki adımlı seçim (dokunma thread'i)
    Shape*    dimFirstShape = nullptr;
    ShapeType dimFirstType  = NONE;
    Shape*                  pendingDimPairA     = nullptr;
    ShapeType               pendingDimPairAGrip = NONE;
    Shape*                  pendingDimPairB     = nullptr;
    ShapeType               pendingDimPairBGrip = NONE;
    // B tarafı orijin ya da bir EKSEN seçildiğinde pendingDimPairB nullptr kalır
    // (hiçbiri gerçek bir Shape değil) — bu alan hangisinin seçildiğini taşır ve
    // "seçim tamamlandı" işaretidir. CMC_GRIP = henüz referans seçilmedi.
    CoincidentMasterCategory pendingDimPairBRef = CMC_GRIP;
    GeometricConstraintType pendingDimPairType  = GC_DISTANCE_H;

    // Boyutsal kısıtlama — Açı, iki adımlı gövde seçimi (dokunma thread'i). Grip değil
    // GÖVDE (BODY_LINE) bazlı seçim kullanır — handleDimPair*'ın grip-hit desenlerinden
    // farklı, bkz. handleAngleMode. Tek dokunuşta BODY_ARC hit'i (Arc'ın kendi açısı)
    // bu iki-adımlı akışa hiç girmez, doğrudan pendingDimensionShape'e (GC_ANGLE) düşer.
    Shape* angleFirstShape = nullptr;
    Shape* pendingAngleA   = nullptr;
    Shape* pendingAngleB   = nullptr; // nullptr + pendingAngleAxisRef != CMC_GRIP: eksene açı
    CoincidentMasterCategory pendingAngleAxisRef = CMC_GRIP;

    // Trim (kırpma) — GL thread'ine ertelenen işlem. trimAt() şekil oluşturup
    // sildiği ve GPU kaynağı ayırdığı için dokunma thread'inde çalıştırılamaz.
    // KUYRUK (2026-11-18, 55. çizim): eskiden tek yuvalı `Shape* pendingTrimShape` idi — yavaş bir kırpma
    // (debug / büyük sahne: 2–4 sn) sürerken gelen dokunuş yuvaya yazılıyor, kırpma bitince yuva sıfırlanıp
    // o dokunuş KAYBOLUYORDU (emülatörde 8 dokunuşun 6'sı), ayrıca bekleyen işaretçi önceki kırpmanın sildiği
    // şekle işaret edebilirdi. Artık yalnız DÜNYA KOORDİNATI kuyruğa girer (dokunma thread'i yazar, mutex);
    // GL thread'i şekli işlem anında yeniden çözer.
    std::deque<std::pair<float, float>> pendingTrimQueue;
    std::mutex pendingTrimMutex;
    // Uzat: Trim ile aynı desen (dokunma thread'i yazar, GL thread'i uygular).
    // Trim'in aksine şekil silmez/yaratmaz — yalnızca bir ucu yerinde taşır.
    // Kuyruk: Kırp ile aynı desen (koordinat kuyruğu + mutex; hedef GL thread'inde işlem anında çözülür).
    std::deque<std::pair<float, float>> pendingExtendQueue;
    std::mutex pendingExtendMutex;
    // Nokta Şekil Üzerinde: GL thread'ine erteleme. İlk seçim (nokta) artık
    // coincidentFirstShape/Type'ta — iki araç birleşti (2026-11-13).
    Shape*    pendingPointOnOwner  = nullptr;
    ShapeType pendingPointOnGrip   = NONE;
    Shape*    pendingPointOnTarget = nullptr;
    // Yuvarlat: iki-adımlı seçim → yarıçap dialogu → GL thread'inde uygulama.
    // Dokunuş konumları da saklanıyor: hangi KÖŞENİN yuvarlatılacağını onlar belirler.
    Shape* filletFirstShape = nullptr;
    float  filletFirstX = 0.0f, filletFirstY = 0.0f;
    Shape* pendingFilletA = nullptr, *pendingFilletB = nullptr;
    float  pendingFilletAX = 0.0f, pendingFilletAY = 0.0f;
    float  pendingFilletBX = 0.0f, pendingFilletBY = 0.0f;
    // Dialog'dan gelen değer bir boyutsal kısıtlama değil, YUVARLATMA yarıçapı mı?
    bool   dimensionApplyIsFillet = false;
    Shape* filletApplyA = nullptr, *filletApplyB = nullptr;
    float  filletApplyAX = 0.0f, filletApplyAY = 0.0f;
    float  filletApplyBX = 0.0f, filletApplyBY = 0.0f;
    // Pah (Chamfer): Yuvarlat ile birebir aynı iki-adımlı akış, sadece yay yerine
    // düz kesme çizgisi konuyor — bkz. ChamferTool.cpp.
    Shape* chamferFirstShape = nullptr;
    float  chamferFirstX = 0.0f, chamferFirstY = 0.0f;
    Shape* pendingChamferA = nullptr, *pendingChamferB = nullptr;
    float  pendingChamferAX = 0.0f, pendingChamferAY = 0.0f;
    float  pendingChamferBX = 0.0f, pendingChamferBY = 0.0f;
    bool   dimensionApplyIsChamfer = false;
    // Son UYGULANAN pah mesafesi / yuvarlatma yarıçapı — dialogun önerisi (kullanıcı kararı,
    // 2026-11-06: "son kullanılan değer"). < 0: henüz yok → kısa bacağın %25'inin altındaki
    // 1-2-5 sayısı (niceRoundDown). Eskiden her seferinde kısa bacağın %25'i (3.75 gibi).
    double  lastChamferDistance = -1.0f;
    bool   scaleApplyCopy = false;
    // Değer dialogu açıkken ilgili şekiller vurgulanır (bkz. updateDialogHighlight).
    bool   dialogHighlightActive = false;
    void   updateDialogHighlight();
    double  lastFilletRadius    = -1.0f;
    // Düzenlenen GC_LENGTH bir PAH KENARINA mı ait? Öyleyse dialogdaki sayı kenarın
    // BOYU değil KESME MESAFESİDİR ve uygulanırken kenar = 2*a*cos(φ) ile çevrilir
    // (bkz. CornerArtifacts::chamferDisplay). `dimensionApplyIsChamfer` ile
    // KARIŞTIRILMASIN — o, Pah ARACININ mesafe dialogunu bekliyor demek.
    bool   dimensionApplyIsChamferEdgeDim = false;
    Shape* chamferApplyA = nullptr, *chamferApplyB = nullptr;
    float  chamferApplyAX = 0.0f, chamferApplyAY = 0.0f;
    float  chamferApplyBX = 0.0f, chamferApplyBY = 0.0f;
    // Öteleme (Offset): TEK adımlı seçim (bir şekle dokun) → mesafe dialogu →
    // GL thread'inde uygulama. Fillet/Chamfer'dan farklı olarak iki-şekilli bir
    // "köşe" aranmıyor — dokunuş konumu yalnızca HANGİ TARAFA ötelenileceğini belirler.
    Shape* pendingOffsetShape = nullptr;
    float  pendingOffsetX = 0.0f, pendingOffsetY = 0.0f;
    bool   dimensionApplyIsOffset = false;
    Shape* offsetApplyShape = nullptr;
    float  offsetApplyX = 0.0f, offsetApplyY = 0.0f;
    // Aynala (Mirror): iki adımlı seçim (şekil → eksen), DİYALOG YOK — ikinci
    // seçim tamamlanınca doğrudan GL thread'inde uygulanır (bkz. Offset'in aksine
    // sayısal bir değer gerekmiyor). Eksen bir Line ise pendingMirrorAxisLine
    // dolu, X/Y eksenine dokunulduysa nullptr + pendingMirrorAxisRef.
    Shape* mirrorFirstShape = nullptr;
    Shape* pendingMirrorShape = nullptr;
    Shape* pendingMirrorAxisLine = nullptr;
    CoincidentMasterCategory pendingMirrorAxisRef = CMC_GRIP;
    // Dizi (Array): iki adımlı — ÖNCE şekil, SONRA ikinci bir dokunuş; iki dokunuş
    // arasındaki vektör art arda kopyalar arası ADIM'ı belirler (yön + mesafe tek
    // seferde). Ardından TEK bir dialog: kaç örnek (orijinal dahil toplam).
    Shape* arrayFirstShape = nullptr;
    float  arrayFirstX = 0.0f, arrayFirstY = 0.0f;
    Shape* pendingArrayShape = nullptr;
    float  pendingArrayDX = 0.0f, pendingArrayDY = 0.0f;
    bool   dimensionApplyIsArray = false;
    Shape* arrayApplyShape = nullptr;
    float  arrayApplyDX = 0.0f, arrayApplyDY = 0.0f;
    // Döndür/Ölçekle: Dizi ile AYNI iki-adımlı desen — şekil → ikinci dokunuş bir
    // PİVOT noktası belirler (grip'e denk gelirse tam grip konumu, yoksa serbest
    // nokta) → TEK dialog (açı/katsayı).
    Shape* rotateFirstShape = nullptr;
    Shape* pendingRotateShape = nullptr;
    float  pendingRotatePivotX = 0.0f, pendingRotatePivotY = 0.0f;
    bool   dimensionApplyIsRotate = false;
    Shape* rotateApplyShape = nullptr;
    float  rotateApplyPivotX = 0.0f, rotateApplyPivotY = 0.0f;
    // Dialogdan: toplam örnek sayısı ve "tam tur" (adım = 360°/adet, double'da — elle
    // yazılan 51.429 gibi yuvarlanmış bir değer CNC'de birikerek kayardı).
    int    rotateApplyCount = 2;
    bool   rotateApplyFullCircle = false;
    Shape* scaleFirstShape = nullptr;
    Shape* pendingScaleShape = nullptr;
    float  pendingScalePivotX = 0.0f, pendingScalePivotY = 0.0f;
    bool   dimensionApplyIsScale = false;
    Shape* scaleApplyShape = nullptr;
    float  scaleApplyPivotX = 0.0f, scaleApplyPivotY = 0.0f;
    // Kutu Seçimi: dokunma thread'i başlangıç/anlık köşeleri yazar, GL thread'i hem
    // canlı önizleme dikdörtgenini çizer HEM (bırakışta) gerçek seçimi uygular —
    // Faz 1 araçlarının pending-state desenini izliyor ama BURADA "uygulama" (seçim)
    // da dokunma thread'inde (ModeDispatcher::handleBoxSelectMode) senkron yapılıyor,
    // GL thread'i sadece önizlemeyi çiziyor (seçim state'i zaten sahne kilidi korumalı).
    bool   boxSelectActive = false;
    float  boxSelectStartX = 0.0f, boxSelectStartY = 0.0f;
    float  boxSelectCurX = 0.0f, boxSelectCurY = 0.0f;
    // Kısıtlama silme: dokunma thread'i İNDEKS yazar, GL thread'i uygular.
    // İndeks kullanmak güvenli çünkü bu iki değer yalnızca DELETE_CONSTRAINT
    // modunda yazılır ve processPendingUpdates() içinde, kısıtlama listelerini
    // değiştirebilecek DİĞER tüm bekleyen işlemlerden ÖNCE tüketilir.
    // -1 = bekleyen silme yok.
    int pendingDeleteGeomIndex = -1;
    int pendingDeleteCoincidentIndex = -1;

    // Ölçü etiketi sürükleme: hangi geometricConstraints indeksi sürükleniyor, -1 = yok.
    // Kısıtlama listesini değiştirebilecek başka hiçbir işlemle (silme/ekleme) AYNI ANDA
    // aktif olamaz — Kotlin tarafı sürükleme boyunca tek parmak, tek dokunma dizisi garanti eder.
    int draggingDimensionIndex = -1;

    // Boyutsal kısıtlama — Kotlin dialog round-trip state'i. Seçim tamamlanınca
    // (tek-şekil veya grip-çifti) render() mevcut değeri hesaplayıp buraya yazar
    // ve dialogAwaitingValue=true yapar; UI thread bunu poll edip dialog açar,
    // kullanıcı onaylayınca applyDimensionValue() çağrılır (bu da ayrı bir
    // "uygula" bayrağı set eder, render() bir sonraki karede gerçek addXXX
    // çağrısını yapar). Diğer pending-* alanlarının aksine bu akış SENKRON
    // DEĞİL — bir kullanıcı etkileşimi (dialog) boyunca kareler arasında bekler.
    bool                     dimensionAwaitingValue = false;
    double                    dimensionDefaultValue  = 0.0f;
    GeometricConstraintType  dimensionApplyType     = GC_LENGTH;
    Shape*                   dimensionApplyShapeA   = nullptr;
    ShapeType                dimensionApplyGripA    = NONE;
    Shape*                   dimensionApplyShapeB   = nullptr;
    ShapeType                dimensionApplyGripB    = NONE;
    // Sadece GC_ANGLE için anlamlı (bkz. GeometricConstraint::axisRef) — diğer
    // tüm tiplerde varsayılan (CMC_GRIP) bırakılır, addXXX çağrısında yok sayılır.
    CoincidentMasterCategory dimensionApplyAxisRef  = CMC_GRIP;
    bool                     dimensionValueReady    = false;
    double                    dimensionValueToApply  = 0.0f;

    // Sabit Nokta — dimensionAwaitingValue/dimensionValueReady ile AYNI round-trip
    // deseni ama TAMAMEN AYRI/paralel state: iki değer taşır (X ve Y) VE negatif/sıfır
    // değerlere izin verir (dimensionValueToApply'ın dialog'daki "value > 0f" kontrolü
    // burada uygulanmaz) — paylaşılan pipeline'a karışmadan yeni bir dal.
    bool      fixedPointAwaitingValue = false;
    double     fixedPointDefaultX = 0.0f, fixedPointDefaultY = 0.0f;
    Shape*    fixedPointApplyShape = nullptr;
    ShapeType fixedPointApplyGrip  = NONE;
    bool      fixedPointValueReady = false;
    bool      fixedPointIsDraft = false;    // istek henüz oluşmamış şeklin ilk noktası için (beginFirstPoint)
    double     fixedPointXToApply = 0.0f, fixedPointYToApply = 0.0f;

    InputHandler* inputHandler = nullptr;
    DrawingManager* drawingManager = nullptr;

    std::atomic<bool> isReady{false};
    std::atomic<bool> needsReload{false};

    // Eksen çizgileri ve orijin noktası
    GLuint axisVAO  = 0, axisVBO   = 0;
    GLuint originVAO = 0, originVBO = 0;
    bool axisXSelected   = false;
    bool axisYSelected   = false;
    bool originSelected  = false;
    bool gridEnabled     = false;
    void setupAxes();
    void drawAxes();
    void drawBoxSelectPreview();

    bool lastTouchWasMiss = false;

    // Parmak modunda araçlarla nişan alma (aimTouch). Parmak ucu kalın olduğundan dokunuş geniş alanda arar ve uçlar
    // gövdeden önce gelir: kısa çizginin gövdesi hiç seçilemez. Artı kesin bir nokta, alan yarıya iner.
    static constexpr float kAimPickScale = 0.5f;
    float pickScale = 1.0f;        // son dokunuşun arama alanı (Kırp / Uzat hedefi karede yeniden arar, orada da geçerli)
    bool pickAiming = false, aimPlacing = false;
    float aimWorldX = 0.0f, aimWorldY = 0.0f;
    void aimSelect(int phase, float x, float y);
    float handleShiftX = 0.f, handleShiftY = 0.f;   // tutulan nokta − parmak (dünya)
    void drawPickAim();

    PendingUpdate nextUpdate;
    // Kutu Seçimi'nin toplu taşıması: dokunma thread'i (InputHandler) SADECE deltayı
    // biriktirir, gerçek GL çağrısı gerektiren öteleme GL thread'inde (processPendingUpdates)
    // yapılır — nextUpdate ile AYNI erteleme deseni (bkz. CONTEXT.md "Kutu Seçimi").
    bool  multiDragPending = false;
    float multiDragDX = 0.0f, multiDragDY = 0.0f;
    void updateViewMatrix();
    void screenToWorld(float screenX, float screenY, float& worldX, float& worldY);
    void drawConstraints();

    // ── Kısıtlama ikonlarının konum hesabı ──────────────────────────────────
    // Hem drawConstraints() (çizim) hem handleDeleteConstraintMode() (hit-test)
    // bu üç fonksiyonu kullanır. İki ayrı kopya OLMAMASI kritik: konum hesabı
    // ikiye ayrılırsa zamanla birbirinden kayar ve ikona dokunmak ıskalar.
    // Boyutsal kısıtlamanın ölçü çizgisinin iki ucu:
    bool constraintDimensionSegment(const GeometricConstraint& gc,
                                    float& x1, float& y1, float& x2, float& y2) const;
    // Açı kısıtlamasının ölçü yayı: köşe (vx,vy), başlangıç açısı ve süpürme (radyan):
    bool constraintAngleWedge(const GeometricConstraint& gc,
                              float& vx, float& vy, float& fromRad, float& sweepRad) const;
    // İkonun çapası (merkezi). side: 0 = gc.shape tarafı, 1 = gc.shapeB tarafı
    // (yalnızca her iki şekilde de ikon çizilen Paralel/Eş Uzunluk için anlamlı).
    // O taraf için ikon çizilmiyorsa (kısa çizgi, dejenere geometri) false.
    bool constraintIconAnchor(const GeometricConstraint& gc, int side,
                              float& outX, float& outY) const;
};

#endif