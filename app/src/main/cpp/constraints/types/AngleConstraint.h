#ifndef SIMPLE_SKETCH_ANGLECONSTRAINT_H
#define SIMPLE_SKETCH_ANGLECONSTRAINT_H

#include "../ConstraintTypes.h"

class ShapeBox;
class Line;

class AngleConstraint {
public:
    // ends: çizgi-çizgide açının ölçüldüğü uçlar (GeometricConstraint::angleEnds, a/b sırasıyla) — verilirse valueDeg yönüyle aynen
    // uygulanır; -1 = şu an yakın uçlar ve v / 360−v'den az döndüreni.
    static bool addAngle(ShapeBox* box, Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg, int ends = -1);
    // Çizgi–çizgi açı kaydını ÇÖZMEDEN ekler (değer seçimi addAngle ile aynı). Yalnızca geometriyi
    // zaten tam yerinde üreten araçlar için (Döndür): çağıran, bütün kayıtları ekledikten sonra
    // TEK çözüm + tutarlılık denetimi yapar. Her omurgada ayrı addAngle, 12 dişli çarkta 44 tam
    // sahne çözümü demekti (26. teknik resim: ikinci Döndür 4.3 sn).
    static bool addLineLineAngleDeferred(ShapeBox* box, Shape* a, Shape* b, double valueDeg);
    static bool isAngleLocked(const ShapeBox* box, Shape* shape);

    // Yayın bir ucu (START_POINT / END_POINT) bir şeye BAĞLI mı? Bağ sayılanlar: (a) ucun
    // üyesi olduğu Çakışık grubunda başka üye var ya da grup orijine/eksene çivili; (b) uç bir
    // şeklin üzerinde (GC_POINT_ON_SHAPE, shape == yay, gripA == uç); (c) uçta Sabit Nokta;
    // (d) uç bir Mesafe X/Y/Direkt ölçüsünün ucu. SAYILMAYANLAR: başka bir şeklin ucu bu yayın
    // GÖVDESİ üzerindeyse (gövde bağı) ve teğet. Yayın kendi açısı verilirken hangi ucun
    // yerinde kalacağını seçer (kullanıcı kararı 2026-12-07).
    static bool arcEndIsBound(const ShapeBox* box, const Shape* arc, ShapeType end);

    // Kullanıcının girdiği açı DEĞERİNİN kendisi sıraya duyarlıdır: "b = rotate(a,+value)"
    // ile "a = rotate(b,+value)" (a/b'nin hangi çizgi olarak seçildiği) GENELDE
    // FARKLI hedeflerdir — value SABİT tutulursa biri küçük bir dönüşle ulaşılabilirken
    // diğeri büyük, beklenmedik bir sıçrama gerektirebilir (kullanıcı 2026-08-23'te
    // bildirdi). Value ile (360-value) İKİ ÇİZGİ ARASINDAKİ AÇI olarak GEOMETRİK
    // OLARAK AYNI şeydir (çizgiler yönsüzdür) — addAngle, bu ikisinden HANGİSİ daha
    // az harekete mal oluyorsa onu SEÇİP KALICI OLARAK gc.value'ya yazar (render/
    // edit-dialog hep gc.value'ya güvenir).
    static double pickLeastMotionValue(double aDx, double aDy, double bDx, double bDy, double requestedValueDeg);

    // İki çizgi arasındaki ŞU ANKİ açı, ÇÖZÜCÜNÜN tanımıyla: ortak köşeden (ya da en
    // yakın uçlardan) DIŞARI bakan iki ışın arasındaki kısa açı, [0°, 180°]. Açı
    // dialogunun varsayılan değeri BUNU göstermeli (2026-11-06, V-blok): eskiden ham
    // x1→x2 doğrultularıyla hesaplanıyordu — iç açı 135° iken 45 gösteriyor, kullanıcı
    // "değişmesin" diye onaylayınca çizgi 90° dönüp V'yi ters çeviriyordu.
    static double currentLineLineAngleDeg(const Line* a, const Line* b);

    // Çizgi–EKSEN açısının MENTEŞESİ (2026-11-20; çizgi–çizgideki topolojik menteşe ilkesinin eksene uzantısı).
    // Çizginin TAM BİR ucu bir eksene ya da orijine çivili (Çakışık: AXIS_X / AXIS_Y / ORIGIN) ise menteşe odur:
    // +1 = başlangıç ucu, −1 = bitiş ucu, 0 = belirsiz (ikisi de çivili ya da hiçbiri → çağıran eski mesafe
    // sezgisine — eksene YAKIN uç — düşer). Neden: salt mesafe sezgisi, çizgi eksene paralelken (iki uç eşit
    // uzaklık) menteşeyi değiştirip aynı sayının anlamını 180° kaydırıyordu (Whitworth krank açısı 180° → 181°
    // reddediliyordu; docs/drawings d3 sonu, "addAngle çizgi–eksen büyük atlama" ve "menteşe etki ölçümü").
    static int axisHingeByPin(const ShapeBox* box, Shape* line);

    // Çizgi–eksen açısının GÖRÜNEN şimdiki değeri [0°, 360°): menteşeden serbest uca giden ışının eksenden
    // (X: +X yönü, Y: +Y yönü) CCW açısı — çözücünün residual'ıyla AYNI menteşe kuralı (pin, yoksa eksene yakın uç).
    // Açı dialogunun varsayılan değeri BUNU göstermeli: eskiden ham x1→x2 yönüydü ve menteşe END iken çözücüden
    // 180° farklı sayı öneriyordu.
    static double currentLineAxisAngleDeg(const ShapeBox* box, Line* line, CoincidentMasterCategory axisRef);

    // İki çizgi gerçek bir köşe oluşturmuyor mu? Köşe: uçları dokunan ya da Yuvarlat/Pah ile
    // bağlı çizgiler (kesişim noktasına uzaklıkları eşit); orada iç açı anlamlıdır. Köşe
    // yoksa (ör. birini kesen ya da ona uzak duran çizgi) 15° ile 165° aynı doğruların iki yanıdır.
    static bool linesFormNoCorner(const Line* a, const Line* b);

    // Etiket ve dialogda gösterilen açı: köşe yoksa küçük olan yan.
    static double displayLineLineAngleDeg(const Line* a, const Line* b);

    // Kullanıcının dialogdan girdiği açı. Köşe yoksa değer gösterilen (küçük)
    // yana göre yorumlanır; tutmazsa öteki yan denenir. Olmazsa mevcut açıyı söyler.
    // Arayüzden girilen çizgi-EKSEN açısı (kullanıcı kararları 2026-12-20). Eksen iki yöne uzanır; yazılan sayı (≤ 180) çizginin
    // BULUNDUĞU yarıda uygulanır ve yazıldığı gibi görünür:
    //   YENİ ölçü: eksenin artı ya da eksi ucundan ölçülen iki adaydan çizgiyi AZ DÖNDÜREN seçilir (sola yatık çizgiye 50
    //              yazınca çizgi sağa devrilmez); eşitlikte artı uç.
    //   DÜZENLEME: ölçü hangi uçtan gösteriliyorsa oradan ölçülmeye devam eder.
    // Düzenlemede ölçünün YÖNÜ de korunur: 170 → 185 çizgiyi 180'in öbür yanına geçirir, yay yerinde kalır. Yeni ölçüde
    // 180'den büyük sayı artı uçtan saat yönünün tersinedir.
    static bool addAxisAngleFromUser(ShapeBox* box, Line* line, CoincidentMasterCategory axisRef, double typedDeg);
    // Açı penceresinin önereceği değer: ölçü varsa görünen sayısı, yoksa şu anki açı (köşe yapmayanlarda ve eksende dar yan).
    static double proposedAngleDeg(ShapeBox* box, Line* a, Line* b, CoincidentMasterCategory axisRef);
    static bool addAngleFromUser(ShapeBox* box, Shape* a, Shape* b, CoincidentMasterCategory axisRef, double valueDeg);
};

#endif // SIMPLE_SKETCH_ANGLECONSTRAINT_H
