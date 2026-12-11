#ifndef SIMPLE_SKETCH_COINCIDENTCONSTRAINT_H
#define SIMPLE_SKETCH_COINCIDENTCONSTRAINT_H

#include "../ConstraintTypes.h"
#include <vector>
#include <utility>

class ShapeBox;

class CoincidentConstraint {
public:
    static bool addCoincident(ShapeBox* box, Shape* a, ShapeType aType, Shape* b, ShapeType bType);
    static bool linkCoincident(ShapeBox* box, Shape* a, ShapeType aType, Shape* b, ShapeType bType);
    // ÇAKIŞIKLIĞIN KAPSADIĞI (fazlalık) GC_POINT_ON_SHAPE kısıtlamalarını temizler:
    // bir grip, hedef şeklin bir grip'iyle ZATEN çakışıksa "o şeklin üzerinde" demek
    // fazlalıktır ve sistemi gereksiz yere aşırı kısıtlı yapar. `linkCoincident` bunu
    // kendi eklediği bağ için yapar; bu SÜPÜRME ise TÜM sahneyi tarar (yükleme sonrası
    // eski projeleri onarmak için — bkz. JsonSerializer::load).
    static int dropRedundantPointOnShape(ShapeBox* box);

    // TEĞET bir çiftin KESİM KÖŞESİNİ tek noktaya kaynaklar; kaynaklanan köşe sayısını
    // döner. Kırp'tan sonra ve yükleme sırasında çalışır (eski dosyalar onarılsın diye).
    //
    // NE ONARIR (2026-09-04, kullanıcı bildirdi: *"teğet noktalarında bir nokta görmeyi
    // beklerken iki adet nokta var"*): Kırp bir kesim ucunu AYNI KONUMDAKİ mevcut uca
    // `kTrimJoinEps` (MUTLAK 0.1 birim) içinde bakarak çakışık yapar. Teğet bir köşede
    // bu eşik YETMEZ: teğetlik `eps` kadar bozuksa iki uç `2*sqrt(2*r*eps)` kadar,
    // yani KARE KÖK hızıyla ayrılır (ölçülen: r=20'de 0.18–0.26 birim). Eşiğin dışında
    // kalan uç kaynaklanmaz, yerine `GC_POINT_ON_SHAPE` düşer — o da köşeyi KAPATMAZ:
    // iki uç ayrı ayrı doğru/çember üzerinde kalır, ekranda İKİ NOKTA görünür ve
    // "Yeniden Hesapla" da onları birleştiremez (onları aynı yapan bir denklem yoktur).
    //
    // NEDEN GÜVENLİ: kural yalnızca A ile B ARASINDA GC_TANGENT VARKEN ve A'nın bir UCU
    // `GC_POINT_ON_SHAPE` ile B'ye bağlıyken çalışır. Teğetlik gereği B'nin üzerinde A'nın
    // geçtiği TEK nokta vardır (değme noktası), yani o uç zaten değme noktasıdır; B'nin
    // oraya `Geometry::tangentCornerTolerance` kadar yakın bir UCU varsa o da aynı köşedir.
    // Yanlış ucu kaynaklama riski yok: bir yayın ÖTEKİ ucu köşeden yay boyu kadar uzaktır.
    static int weldTangentCorners(ShapeBox* box);
    static bool addCoincidentToAxis(ShapeBox* box, CoincidentMasterCategory category, Shape* slave, ShapeType slaveType);
    static void removeConstraintsFor(ShapeBox* box, Shape* shape);
    static bool removeCoincidentGroupAt(ShapeBox* box, int index);

    static int findGroupFor(const ShapeBox* box, Shape* shape, ShapeType type);
    // `s` ile ÇAKIŞIK gruplar üzerinden bağlı şekiller (s dahil). Uzak hedefe bağlanırken rijit ön öteleme kümesi
    // (2026-11-29, metamorfik tohum 16 / 4 — bkz. addCoincident, GeometricConstraints::addSymmetric).
    static std::vector<Shape*> coincidentCluster(const std::vector<CoincidentGroup>& groups, Shape* s);
    static bool getGripPosition(const ShapeBox* box, Shape* shape, ShapeType type, double& outX, double& outY);
    static std::vector<std::pair<double,double>> getAllGripPositions(const ShapeBox* box, Shape* exclude = nullptr);
    // Snap hedefleri KİMLİKLERİYLE (2026-11-17, snap'le otomatik kısıt): getAllGripPositions ile AYNI sıra ve küme
    // (o bundan türetilir). shape == nullptr: orijin.
    struct GripRef { double x, y; Shape* shape; ShapeType part; };
    static std::vector<GripRef> getAllGripRefs(const ShapeBox* box, Shape* exclude = nullptr);
    // Şeklin HERHANGİ bir grip'i pin'i CMC_GRIP olmayan (orijin / X / Y ekseni) bir gruptaysa true.
    // 2026-11-15'e kadar gövde sürüklemesini engelleyen kural buydu (ModeDispatcher); 49. teknik
    // resimde eksene çivili çeneyi gövdeden kilitlediği için yerini isBodyDragBlockedByPin aldı.
    // Şu an uygulamada çağıran yok; ayrım gerektirmeyen bir sorgu olarak duruyor.
    static bool hasAxisPinnedGrip(const ShapeBox* box, Shape* shape);
    // Gövde sürüklemesi (BODY_LINE / BODY_ARC / BODY_ELLIPSE) çözücüye sorulmadan engellenmeli mi.
    // ModeDispatcher ve test düzeneği (deviceDragFrame) AYNI kararı buradan okur. 2026-11-16'dan beri
    // (50. teknik resim, KULLANICI KARARI "dönerek izlesin") HİÇBİR pin engellemez — her zaman false:
    // orijine çivili şeklin gövdesi de çözücüye gider; rijit öteleme orijini bozduğu için 1. faz
    // oturmaz, 2. faz şekli parmağa en yakın geçerli konuma (orijin etrafında dönerek) oturtur.
    // Gerçekten oynayamayan (tam kısıtlı) şekil enforceConstraintsStrict'in tam kısıtlı kapısında
    // SESSİZCE reddedilir. Önceden (2026-11-15 … 11-16) ORİJİN pini engelliyor, şekil tam kısıtlı
    // değilse ModeDispatcher her karede sahte "çelişiyor" bildirimi veriyordu (kulis gövdeden
    // dönmüyordu). Eksene (X / Y) çivili grip zaten engellemiyordu (projectBodyDragOntoPinnedAxis).
    static bool isBodyDragBlockedByPin(const ShapeBox* box, Shape* shape, ShapeType part);
    // Gövde parmağa taşındıktan (updateFromGrip) sonra, çözümden önce: şeklin eksene çivili
    // grip'lerinin HEPSİ aynı eksendeyse (yalnız X ya da yalnız Y, en az bir tane) şekli o eksene
    // dik yönde rijit öteleyip ilk çivili grip'i eksene geri getirir (grip sürüklemesindeki "eksene
    // pinli: dik koordinatı 0'a kilitle" kuralının gövdedeki karşılığı). Farklı eksenler ya da
    // orijin pini varsa hiçbir şey yapmaz (çözücüye kalır).
    static void projectBodyDragOntoPinnedAxis(const ShapeBox* box, Shape* shape, ShapeType part);
    static CoincidentMasterCategory gripPinCategory(const ShapeBox* box, Shape* shape, ShapeType type);
};

#endif // SIMPLE_SKETCH_COINCIDENTCONSTRAINT_H
