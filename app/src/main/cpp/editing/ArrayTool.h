#ifndef SIMPLE_SKETCH_ARRAYTOOL_H
#define SIMPLE_SKETCH_ARRAYTOOL_H

#include "../primitives/Shape.h"
#include <functional>
#include <vector>

class ShapeBox;

class ArrayTool {
public:
    // Kopyalar omurga çizgileri + kısıtlarla bağlı (bkz. ArrayTool.cpp linkArray) ve her
    // kısıt eklemesi alt-grafı çözüyor: süre adetle ~karesel büyür. Sınır, el ile
    // çizilen bir eskizde makul bir dizinin çok üstünde tutuldu.
    static constexpr int kMaxCount = 200;   // üretilen toplam şekil (profilde parça × adet)
    // Parmakla verilen adım yatay/dikeye bu kadar (derece) yakınsa TAM eksene oturur.
    static constexpr double kAxisSnapDeg = 5.0;
    // Yay ucu komşu dizide eklemliyse: verilen adım komşunun adımına bu oranda (|Δ| / |adım|) yakınsa komşunun adımına oturur.
    static constexpr double kStepSnapFraction = 0.02;
    // target: Nokta/Çizgi/Yay/Halka (v1 kapsamı). (dx,dy): art arda iki kopya
    // arasındaki adım vektörü. count: TOPLAM örnek sayısı (orijinal dahil) —
    // count-1 yeni kopya, k=1..count-1 için target + k*(dx,dy)'de oluşturulur ve
    // orijinale kısıtlarla bağlanır (adım tek bir ölçüde yaşar).
    // target kapalı bir profilin parçasıysa bütün profil tek adım ölçüsüyle çoğaltılır.
    static bool arrayAt(ShapeBox* box, Shape* target, double dx, double dy, int count);
    // Kapalı profilde bir parça ve sıradaki parçaya bağlandığı uçları.
    struct ProfilePart { Shape* shape; ShapeType entry, exit; };
    // target'tan uç uca yürüyerek kapalı döngüyü toplar (target ilk). Eklemler konuma
    // bakılarak bulunur; dal varsa ya da döngü kapanmıyorsa false. Dizi ve Döndür ortak.
    static bool closedProfile(ShapeBox* box, Shape* target, std::vector<ProfilePart>& out);
    // Dizi / Döndür'ün çoğalttığı parça listesi (kullanıcı kararı 2026-11-11, kremayer): target kapalı
    // profildeyse bütün profil (closed = true); değilse uç uca bağlı AÇIK zincir, bir uçtan ötekine
    // sıralı (closed = false; son parçadan ilke eklem YOK); o da yoksa yalnız target.
    // Açık zincir dallanan eklemde kesilir (Aynala'daki connectedChain ile aynı kural).
    static void profileParts(ShapeBox* box, Shape* target, std::vector<ProfilePart>& out, bool& closed);
    static bool hasTangentBetween(ShapeBox* box, Shape* a, Shape* b);
    // Zaten bir dizinin (omurgalı Döndür / Dizi) üyesi mi (grupta kendisi + yardımcı omurga çizgisi).
    static bool isArrayMember(ShapeBox* box, Shape* sh);
    // Komşusu zaten dizi üyesi olan YAY parçasının kopya uçlarını, kopyada tam çakışık duran komşu dizi ucuna bağlar
    // (dişli dip yayı). `inst[i][k]` = parça i'nin k. örneği; `scale` = uzunluk ölçeği (tolerans 1e-6 × ölçek).
    static void snapStepToNeighbourArray(ShapeBox* box, const std::vector<ProfilePart>& parts, double& dx, double& dy);
    static void linkArcEndsToNeighbourArrays(ShapeBox* box, const std::vector<ProfilePart>& parts, bool closed,
                                             const std::vector<std::vector<Shape*>>& inst, int count, double scale);
    // target'ı içeren kapalı profilin parça sayısı; kapalı profil değilse 1.
    static int profilePartCount(ShapeBox* box, Shape* target);
    // target'tan iki yöne uç uca bağlı parçalar (target dahil). stopAt(x, y) true dönen
    // eklemden geçilmez; dallanan eklemde zincir kesilir. Çizgi/yay değilse yalnız target.
    static void connectedChain(ShapeBox* box, Shape* target, const std::function<bool(double, double)>& stopAt,
                               std::vector<Shape*>& out);
};

#endif // SIMPLE_SKETCH_ARRAYTOOL_H
