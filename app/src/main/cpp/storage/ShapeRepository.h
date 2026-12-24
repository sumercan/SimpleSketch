#ifndef SIMPLE_SKETCH_SHAPEREPOSITORY_H
#define SIMPLE_SKETCH_SHAPEREPOSITORY_H

#include "../primitives/Shape.h"
#include "../primitives/Point.h"
#include "../primitives/Line.h"
#include "../primitives/Arc.h"
#include "../primitives/Ring.h"
#include "../primitives/Ellipse.h"
#include "../constraints/ConstraintTypes.h"
#include <string>
#include <vector>

class ShapeBox;

/** Seçili olan ve TAŞI tutamağının sürükleyeceği parça (2026-12-23). count > 1: hepsi birlikte ötelenir. */
struct SelectedPart {
    int count = 0;
    SelectionResult sel;
    bool grip = false;      // yalnız bir ucu seçili: yalnız o uç taşınır
    bool derived = false;   // hesaplanmış kesişim noktası: taşınamaz
};

class ShapeRepository {
public:
    static Point* create_point(ShapeBox* box, double x, double y, float r, float g, float b, float s);
    static Line*  create_line(ShapeBox* box, double x1, double y1, double x2, double y2,
                              float thickness, float r, float g, float b);
    static Arc*   create_arc(ShapeBox* box, double cx, double cy, double sx, double sy, double ex, double ey,
                             float thickness, float r, float g, float b);
    static Ring*  create_ring(ShapeBox* box, double x, double y, double radius, float thickness,
                              int segments, float r, float g, float b);
    // Dikdörtgen: 4 bağımsız Line + köşelerde linkCoincident + kenarlarda addHorizontal/
    // addVertical ile inşa edilir (yeni bir primitif tipi DEĞİL — CONTEXT.md "Faz 2" notu).
    // GL çağrısı yapmaz (reloadGPU/pushState çağırmaz) — çağıran (RectDrawTool::drawPreview)
    // LineDrawTool ile aynı desende bunları GL thread'inde kendisi yapar.
    static void   create_rect(ShapeBox* box, double x1, double y1, double x2, double y2,
                              float thickness, float r, float g, float b);
    // Düzgün çokgen: N bağımsız Line + köşelerde linkCoincident (KAPALI döngü —
    // son kenarın ucu İLK kenarın başına da bağlanır, Rectangle/Polyline'ın açık
    // zincirinden farkı bu). H/V YOK (genel yönelim) — CONTEXT.md "Çokgen" notu.
    // sides<3 veya radius çok küçükse reddeder (reportConstraintConflict + false).
    static bool   create_polygon(ShapeBox* box, double cx, double cy, double radius, int sides,
                                 float thickness, float r, float g, float b);
    // Elips: gerçek yeni bir primitif (Faz 2'nin son aracı) — eksen-hizalı, döndürme
    // YOK (v1 kapsamı). Kesişim/Teğet/Paralel gibi "daire" varsayan kısıtlamalara
    // KATILMIYOR (bilinçli sınır, Ellipse.h'ye bkz.).
    static Ellipse* create_ellipse(ShapeBox* box, double cx, double cy, double rx, double ry,
                                   float thickness, int segments, float r, float g, float b);

    static void reloadGPU(ShapeBox* box);
    /** Dokunulan yerdeki uç ya da şekil; seçimi DEĞİŞTİRMEZ. */
    static SelectionResult shapeAt(ShapeBox* box, float worldX, float worldY, float tolerance);
    static SelectionResult findShapeAt(ShapeBox* box, float worldX, float worldY, float tolerance);
    // Dokunuşun bir ŞEKLİN KENDİSİNE (gövdesine) olan uzaklığı — hangi parçasına isabet
    // edildiğinden bağımsız. Gövde seçen modların "en yakın" ölçütü.
    static double bodyDistance(ShapeBox* box, Shape* shape, float worldX, float worldY);
    // Şeklin tolerans içindeki grip'lerinden dokunuşa EN YAKIN olanı (yoksa boş sonuç).
    // Shape::hitTest ilk isabeti döndürür; küçük bir yayda uç, merkezin önüne geçebiliyordu.
    static SelectionResult nearestGripOf(ShapeBox* box, Shape* shape, float worldX, float worldY, float tolerance);
    // ÜST ÜSTE DURAN UÇLAR (2026-11-17, kullanıcı kararı "akıllı tercih + tekrar dokunma"): (anchorShape, anchorPart)
    // ucuyla AYNI NOKTADAKİ (konumu 0.02 × tolerans içinde) bütün görünür uçlar — anchor DAHİL — SABİT sırada (şekil
    // listesinde sondan başa, şekil içinde alt-şekil sırası; seçicilerin eşitlikteki sırası). anchor bir uç değilse boş.
    // Snap ucu var olan noktanın üstüne oturtur ama çakışıklık KURMAZ; aynı noktada bağsız iki uç sık oluşur ve
    // eşitlikte hep aynısı seçildiği için öbürüne ulaşılamıyordu (52. teknik resim: makara merkezi / itici başı).
    static std::vector<SelectionResult> gripsAtSamePoint(ShapeBox* box, Shape* anchorShape, ShapeType anchorPart, float tolerance);
    // SNAP'LE OTOMATİK KISIT (2026-11-17, kullanıcı kararları — 1. aşama: uç + ortho; 2. aşama: eksen, gövde, teğet,
    // açı adımı 0° / 90°). Çizim jesti boyunca KESİNLEŞEN yakalamalar; `firstNew`den itibaren yeni eklenen şekillerin bu
    // konuma TAM oturan (≤ 1e-9 × ölçek) uçlarına:
    //   GRIP    (shape, part; shape == nullptr: orijin) → Çakışık / orijin pini (konum: hedefin CANLI konumu)
    //   AXIS    (axis)                                  → o eksene çakışık (pin)
    //   BODY    (shape)                                 → Nokta Şekil Üzerinde
    //   TANGENT (shape = çember / yay)                  → yeni ÇİZGİ ile Teğet + o ucu Nokta Şekil Üzerinde
    // Zaten aynı gruptaysa / varsa atlanır. `ortho`: son nokta tam yatay / düşey kesinleşti → yeni çizgilerden tam yatay /
    // düşey olana Yatay / Dikey. Geometri zaten kısıtları sağlar; çözüm hiçbir şeyi oynatmaz. Döner: eklenen kısıt sayısı.
    struct SnapTarget {
        enum Kind { GRIP, AXIS, BODY, TANGENT } kind = GRIP;
        Shape* shape = nullptr; ShapeType part = NONE;
        CoincidentMasterCategory axis = CMC_GRIP;
        double x = 0.0, y = 0.0;   // AXIS / BODY / TANGENT: kesinleşen konum
    };
    static int applySnapConstraints(ShapeBox* box, size_t firstNew, const std::vector<SnapTarget>& targets, bool ortho);
    // En-yakın-gövde karşılaştırması: yardımcı geometri normal bir adaya her zaman kaybeder.
    static bool nearerBody(bool candConstruction, double candDist, bool bestConstruction, double bestDist);
    // Bütün şekle uygulanan kısıtlamalar için: GÖVDESİ en yakın şekil (grip önceliği yok).
    static SelectionResult findShapeNearestBody(ShapeBox* box, float worldX, float worldY, float tolerance);

    static void deleteSelected(ShapeBox* box);
    // Kutu seçimi: dünya koordinatlarında bir dikdörtgen içine düşen HER şekli seçer
    // (mevcut seçim değişir — çağıran önce clearAllSelections çağırmalı). "İçine düşme"
    // her tipin KENDİ tanımlayıcı noktalarından (Line: iki uç, Arc: merkez+iki uç,
    // Ring/Ellipse: merkez, Point: kendisi) EN AZ BİRİNİN kutunun içinde olmasıdır —
    // eğri gövdelerle tam kesişim hesaplamaz (bilinçli basitleştirme).
    static void selectInBox(ShapeBox* box, float minX, float minY, float maxX, float maxY);
    // Bir şekli TÜMÜYLE seçili yapar (gövde + tüm grip'leri). Kutu Seçimi ve
    // Kısıtlama Listesi paneli ortak kullanıyor.
    static void selectWholeShape(Shape* s);
    static SelectedPart selectedPart(ShapeBox* box);
    // Kutu Seçimi'nin toplu taşıması: seçili HER şekli aynı (dx,dy) kadar öteler.
    // GERÇEK GL çağrıları (setupGPU) içerir — bu yüzden SADECE GL thread'inden
    // (ModeDispatcher::processPendingUpdates, render() döngüsünden) çağrılmalıdır,
    // dokunma thread'inden ASLA doğrudan çağrılmamalı (2026-08-25: bu kural İLK
    // turda ihlal edilmişti — InputHandler::handleMove'dan doğrudan çağrılıyordu,
    // EGL context'i olmayan bir thread'de glGenBuffers/glBufferData çalıştırıp GPU
    // durumunu bozuyordu — "tüm şekiller silindi, orijin noktası siyah oldu" olarak
    // görüldü. Artık InputHandler sadece deltayı biriktirir, gerçek işi bu fonksiyon
    // GL thread'inde yapar — nextUpdate/processPendingUpdates ile AYNI desen).
    static void translateSelectedBy(ShapeBox* box, double dx, double dy);
    // `anchor` ile kısıtlama grafında BAĞLI olan tüm şekilleri RİJİT olarak öteler.
    // Kısıtlama çözücüsüne İYİ BİR BAŞLANGIÇ TAHMİNİ vermek için kullanılır
    // (bkz. CoincidentConstraint::addCoincidentToAxis / DimensionalConstraints::addFixedPoint).
    // `exclude` verilirse o şekil ötelenmez. Sürükleme yolunda ŞART: sürüklenen
    // şeklin konumunu parmak zaten belirledi; onu bir de burada ötelemek her karede
    // biriken bir ÇİFT SAYMA olur (ölçüldü 2026-08-30: ray 50 birim yerine 525
    // birim gidiyor, çokgen kenarları 50'den 2.32'ye çöküyordu).
    static void translateSubgraphBy(ShapeBox* box, Shape* anchor, double dx, double dy,
                                    Shape* exclude = nullptr);
    // TEK bir şekli öteler (alt-graf yayılımı YOK). Çağıran hangi şekillerin
    // ötelendiğini kendisi belirliyorsa bunu kullanır — bkz.
    // ConstraintSolver::rigidShiftUnreachedBodyDrag.
    static void translateOneShapeBy(Shape* s, double dx, double dy);
    // Seçili her şeklin isConstruction bayrağını AYRI AYRI ters çevirir (FreeCAD'in
    // "Toggle construction geometry" davranışı) — hiçbir kısıtlama/çözücü etkilenmez,
    // sadece render (bkz. Shape::isConstruction, vertex.glsl uIsConstruction).
    static void toggleConstructionSelected(ShapeBox* box);
    static void clearAllSelections(ShapeBox* box);
    static void clearSelectionsExcept(ShapeBox* box, Shape* keep);
    static bool isDerivedIntersectionPoint(const ShapeBox* box, Shape* shape);
    // TERFİ: türetilmiş bir kesişim noktası, kullanıcı ona bir KISITLAMA bağladığı
    // anda "yan ürün" olmaktan çıkar, tasarımın bir parçası olur — o noktayı
    // `intersectionRecords`ten söker, artık normal bir kullanıcı Nokta'sıdır
    // (sürüklenebilir, projeye kaydedilir, `recalcIntersectionsOf` onu SİLMEZ).
    //
    // NEDEN ŞART (ölçüldü, 2026-08-30): terfi olmadan `removeIntersectionsOf` noktayı
    // `delete` ediyordu ama ona bağlı kısıtlamayı temizlemiyordu; çakışıklık grubunda
    // sarkık pointer kalıyor ve bir sonraki grip okuması `dynamic_cast` içinde
    // SEGV veriyordu (AddressSanitizer ile doğrulandı). Kullanıcının kendi ifadesiyle
    // istediği "tam teğet noktasına başka bir noktayı çakışık yapmak" senaryosu
    // uygulamayı ÇÖKERTİYORDU.
    //
    // Terfi eden nokta türetilmiş kırmızısından normal nokta rengine döner: fark
    // kullanıcıya GÖRSEL olarak da anlatılır.
    // Şekil türetilmiş değilse hiçbir şey yapmaz, false döner.
    static bool promoteDerivedPoint(ShapeBox* box, Shape* shape);
    // Bir Nokta'yı "kullanıcının noktası" rengine boyar (PointDrawTool'un çizdiği
    // gri). Terfi eden noktalar türetilmiş kırmızısını böyle bırakır — terfinin
    // GÖRSEL karşılığı. Hem `promoteDerivedPoint` hem de `removeIntersectionsOf`ün
    // savunma dalı kullanır (o dal terfiyi yerinde yapmak zorunda, bkz. oradaki not).
    static void applyUserPointColor(ShapeBox* box, class Point* pt);
    // Herhangi bir kısıtlama (çakışıklık grubu üyeliği ya da geometrik/boyutsal
    // kısıtlama) bu şekle atıf yapıyor mu? `removeIntersectionsOf`ün savunma
    // katmanı kullanır: kısıtlaması olan bir türetilmiş nokta SİLİNMEZ, terfi eder.
    static bool hasAnyConstraintReferencing(const ShapeBox* box, Shape* shape);
    static void clear(ShapeBox* box);
    // Özellikler paneli: TAM OLARAK bir şekil seçiliyken `getIntersectionData()`'nın
    // (Kesişim hesaplamaları için zaten var olan, tüm şekil tiplerini tek bir union
    // altında toplayan soyutlaması) verdiği koordinatları Türkçe, çok satırlı bir
    // metne çevirir. Salt-okunur — düzenleme yok (bkz. CONTEXT.md). Sıfır/birden
    // fazla şekil seçiliyse boş string döner.
    static std::string getSelectedShapeInfo(const ShapeBox* box);
};

#endif // SIMPLE_SKETCH_SHAPEREPOSITORY_H
