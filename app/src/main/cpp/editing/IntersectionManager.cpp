#include "IntersectionManager.h"
#include "../ShapeBox.h"
#include "../utils/Geometry.h"
#include "../storage/ShapeRepository.h"
#include "../primitives/Point.h"
#include <algorithm>
#include <vector>
#include <utility>

void IntersectionManager::addIntersection(ShapeBox* box, Shape* shapeA, Shape* shapeB,
                                          bool keepEmptyRecord) {
    if (!box || !shapeA || !shapeB) return;
    auto dataA = shapeA->getIntersectionData();
    auto dataB = shapeB->getIntersectionData();
    auto pts = Geometry::intersect(dataA, dataB);

    IntersectionRecord record;
    record.shapeA = shapeA;
    record.shapeB = shapeB;
    if (pts.empty()) {
        // Kesişmiyorlar. Çifti yine de hatırlamamız isteniyorsa noktasız kayıt bırak.
        if (keepEmptyRecord) box->intersectionRecords.push_back(record);
        return;
    }
    const double eps2 = 1e-3; // Grip mesafe eşiği (kare)

    // Kesişen İKİ şeklin KENDİ grip'leri. Bir kesişim noktası zaten var olan bir
    // grip'in TAM ÜZERİNE düşüyorsa oraya ayrıca bir Point YARATILMAZ.
    //
    // NEDEN (kullanıcı bildirimi, 2026-08-29): "köşe noktasından sürükleyince nokta
    // AYRI bir şekilde sürükleniyor, gövdeden tutunca sorun yok." Eğik bir çizginin
    // ucu PointOnShape ile yatay çizgiye bağlandığında o uç ile yatay çizgi GERÇEKTEN
    // kesişir; burada yaratılan Point, `box->shapes`in SONUNA eklendiği ve
    // `ShapeRepository::findShapeAt` listeyi TERS taradığı için çizginin END_POINT
    // grip'ini GÖLGELİYORDU. Kullanıcı eklemi tuttuğunu sanıyor ama hiçbir kısıtlaması
    // olmayan o serbest Point'i sürüklüyor: nokta tek başına gidiyor, çizgiler duruyor.
    //
    // Bu koruma ZATEN vardı ama yalnızca `coincidentGroups` üyelerini tanıyordu —
    // PointOnShape ekleminde çakışıklık grubu YOKTUR. (Aynı sınıf boşluk aynı gün
    // GC_ANGLE'ın menteşe seçiminde de bulundu; bkz. pointOnShapeLinksEnd.) Artık
    // kısıtlama tipinden BAĞIMSIZ: grip oradaysa, kesişim işareti gereksizdir.
    std::vector<std::pair<double,double>> ownGrips;
    const ShapeType gripTypes[] = { START_POINT, END_POINT, CENTER_POINT_ARC,
                                    CENTER_POINT_RING, CENTER_POINT_ELLIPSE, BODY_POINT };
    for (Shape* s : { shapeA, shapeB })
        for (ShapeType t : gripTypes) {
            double gx, gy;
            if (box->getGripPosition(s, t, gx, gy)) ownGrips.push_back({gx, gy});
        }

    // Sahnedeki KULLANICI Nokta'ları da kesişim işaretini bastırır (2026-08-30).
    // İki gerekçe:
    //  1. TERFİ: kısıtlama bağlanınca türetilmiş nokta normal Nokta'ya döner ve
    //     kaydından çıkar. Bu kontrol olmasaydı bir sonraki recalc AYNI konumda
    //     ikinci, sahte bir türetilmiş nokta üretirdi — terfi eden noktanın üstünde
    //     duran, sürüklenemeyen bir ikiz. (Çakışıklıkla terfi edenleri aşağıdaki grup
    //     kontrolü zaten yakalıyordu; PointOnShape ile terfi edende grup YOKTUR.)
    //  2. Kullanıcı zaten oraya bir nokta koyduysa kesişim işareti gereksizdir —
    //     grip koruması hangi gerekçeyle varsa aynısı.
    for (Shape* s : box->shapes) {
        auto* up = dynamic_cast<Point*>(s);
        if (!up) continue;
        if (box->isDerivedIntersectionPoint(s)) continue;   // türetilmiş olan bastırmaz
        ownGrips.push_back({up->x, up->y});
    }

    for (const auto& p : pts) {
        // Grup üyesi ya da kesişen şekillerin KENDİ grip'i olan bir noktanın tam
        // üzerindeyse intersection noktası ekleme
        bool skip = false;
        for (const auto& g : ownGrips) {
            double dx = p.x - g.first, dy = p.y - g.second;
            if (dx * dx + dy * dy < eps2) { skip = true; break; }
        }
        for (const auto& g : box->coincidentGroups) {
            if (skip) break;
            for (const auto& m : g.members) {
                double gx, gy;
                if (box->getGripPosition(m.first, m.second, gx, gy)) {
                    double dx = p.x - gx, dy = p.y - gy;
                    if (dx * dx + dy * dy < eps2) { skip = true; break; }
                }
            }
        }
        if (skip) continue;
        Point* newPt = box->create_point(p.x, p.y, 1.0, 0.0, 0.0, 1.5);
        // Render'da içi boş halka olarak çizilsin diye (bkz. Shape::isDerivedPoint).
        // Terfi edince ShapeRepository::promoteDerivedPoint bunu geri kapatır.
        newPt->isDerivedPoint = true;
        record.resultPoints.push_back(newPt);
    }
    if (!record.resultPoints.empty() || keepEmptyRecord)
        box->intersectionRecords.push_back(record);
}

// Bir kaydın türetilmiş noktalarını sahneden siler (kaydın kendisini SİLMEZ).
// `keepConstrained`: kısıtlaması olan nokta silinmez, terfi eder (aşağıya bak).
static void deleteRecordPoints(ShapeBox* box, IntersectionRecord& rec, bool keepConstrained) {
    for (Point* pt : rec.resultPoints) {
        // SAVUNMA KATMANI (2026-08-30): kısıtlaması olan bir türetilmiş nokta
        // SİLİNMEZ — terfi eder ve sahnede kalır.
        //
        // Asıl terfi kısıtlama eklenirken olur (bkz. ShapeBox::addCoincident ve
        // kardeşleri); burası o yolların BİRİNİN kaçırılmasına karşı ağdır.
        // Kaçırılırsa bedeli sessiz değil ÇÖKMEdir: nokta `delete` edilir ama
        // kısıtlama ona atıf yapmaya devam eder, sonraki grip okuması
        // `dynamic_cast` içinde SEGV verir (ASan ile ölçüldü). `clear()` gibi
        // her şeyi yıkan yollar bu fonksiyona `shape == nullptr` ile gelmez —
        // onlar kendi temizliklerini yapar, kısıtlama listeleri de boşalır.
        //
        // Burada `promoteDerivedPoint` ÇAĞRILMAZ: o fonksiyon tam şu anda
        // gezindiğimiz `intersectionRecords` / `resultPoints` vektörlerinden
        // eleman siler — iterator'ları geçersiz kılardı. Kaydın tamamı zaten
        // çağıranda siliniyor, dolayısıyla noktayı `delete` ETMEMEK terfi için
        // yeterli: hiçbir kayda ait olmayan nokta artık türetilmiş değildir.
        if (keepConstrained && box->hasAnyConstraintReferencing((Shape*)pt)) {
            ShapeRepository::applyUserPointColor(box, pt);
            continue;
        }
        box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), pt), box->shapes.end());
        box->points.erase(std::remove(box->points.begin(), box->points.end(), pt->body), box->points.end());
        box->size--;
        delete pt;
    }
    rec.resultPoints.clear();
}

void IntersectionManager::removeIntersectionsOf(ShapeBox* box, Shape* shape) {
    if (!box) return;
    auto it = box->intersectionRecords.begin();
    while (it != box->intersectionRecords.end()) {
        if (shape == nullptr || it->shapeA == shape || it->shapeB == shape) {
            deleteRecordPoints(box, *it, /*keepConstrained=*/shape != nullptr);
            it = box->intersectionRecords.erase(it);
        } else {
            ++it;
        }
    }
}

void IntersectionManager::removeRecordsContaining(ShapeBox* box, const std::vector<Shape*>& points) {
    if (!box || points.empty()) return;
    auto it = box->intersectionRecords.begin();
    while (it != box->intersectionRecords.end()) {
        bool hit = false;
        for (Point* pt : it->resultPoints)
            if (std::find(points.begin(), points.end(), (Shape*)pt) != points.end()) { hit = true; break; }
        if (hit) {
            deleteRecordPoints(box, *it, /*keepConstrained=*/true);
            it = box->intersectionRecords.erase(it);
        } else {
            ++it;
        }
    }
}

// Sürükleme BAŞINDA: şeklin kesişim noktaları kaldırılır (sürükleme boyunca eski konumda asılı
// kalmasınlar), ama ÇİFT KAYITLARI KALIR. Bırakınca recalcIntersectionsOf yalnız kayıtlı çiftleri
// tazeler (2026-09-02 kuralı); eskiden sürükleme başında removeIntersectionsOf kayıtları da
// siliyordu ve tazelenecek çift kalmıyordu: kullanıcının kesişim aracıyla kurduğu nokta, bir
// çizginin ucunu sürükleyince KALICI olarak kayboluyordu, Yeniden Hesapla da getirmiyordu
// (2026-11-12, kullanıcı bildirimi, telefonda). Kısıtlı (terfi etmiş) noktalar zaten silinmez.
void IntersectionManager::clearIntersectionPointsOf(ShapeBox* box, Shape* shape) {
    if (!box || !shape) return;
    for (auto& rec : box->intersectionRecords)
        if (rec.shapeA == shape || rec.shapeB == shape)
            deleteRecordPoints(box, rec, /*keepConstrained=*/true);
}

void IntersectionManager::recalcIntersectionsOf(ShapeBox* box, Shape* shape) {
    if (!box || !shape) return;

    // YALNIZCA ZATEN KAYITLI ÇİFTLER tazelenir — yeni çift İCAT EDİLMEZ.
    //
    // NEDEN (kullanıcı bildirimi, 2026-09-02): Kesişim aracı kullanıcıya iki şekli
    // TEK TEK seçtirir (bkz. ModeDispatcher::handleIntersectionMode), yani kayıtlar
    // kullanıcının NİYETİDİR. Bu fonksiyon ise eskiden sahnedeki HER şekle karşı
    // yeniden tarama yapıyordu: bir şekle dokunmak, kullanıcının hiç istemediği
    // çiftler için de kesişim noktası doğuruyordu. Bunun görünen yüzü kayıt/yükleme
    // tutarsızlığıydı — yükleme dosyadaki ÇİFTLERİ oynattığı için açılan sahne az,
    // ilk sürüklemeden sonraki sahne çok nokta içeriyordu. Kullanıcının ifadesiyle:
    // *"dosyayı açtığımda bazı kesişimlerin kalktığını gördüm; şekli oynatmaya
    // çalıştığımda tekrar geldi."* (ölçüldü: açılışta 3 kayıt/6 nokta, tek bir
    // sürüklemeden sonra 4 kayıt/7 nokta.)
    //
    // Çift, şekiller geçici olarak ayrılsa bile UNUTULMAZ (keepEmptyRecord=true):
    // yeniden kesiştiklerinde nokta kendiliğinden geri gelir.
    std::vector<std::pair<Shape*, Shape*>> pairs;
    for (const auto& rec : box->intersectionRecords)
        if (rec.shapeA == shape || rec.shapeB == shape)
            pairs.push_back({rec.shapeA, rec.shapeB});
    if (pairs.empty()) return;

    removeIntersectionsOf(box, shape);
    for (const auto& p : pairs) addIntersection(box, p.first, p.second, true);
}
