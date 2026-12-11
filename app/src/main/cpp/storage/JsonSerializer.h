#ifndef SIMPLE_SKETCH_JSONSERIALIZER_H
#define SIMPLE_SKETCH_JSONSERIALIZER_H

#include <string>

class ShapeBox;

class JsonSerializer {
public:
    static std::string save(ShapeBox* box);

    // clear() + JSON'dan şekilleri/kısıtlamaları geri yükler. Geçmişe dokunmaz.
    static bool loadShapes(ShapeBox* box, const std::string& data);

    // DIŞARIDAN gelen veriyi (kullanıcının açtığı dosya) sahneye DOKUNMADAN denetler:
    // loadShapes'in okuduğu her alan doğru tipte mi, her indeks şekil listesinin
    // içinde mi, sayılar sonlu mu, segment sayısı makul mü. false → dosya reddedilir;
    // yükleme hiç başlamaz, mevcut sahne ve dosyanın kendisi korunur.
    static bool validate(const std::string& data);

    // Ring/Ellipse segment sayısının kabul edilen aralığı. Üst sınır yoksa dosyadaki
    // tek bir sayı (ör. 2 milyar) GPU tamponu için sınırsız bellek ayırtır.
    static constexpr int kMinSegments = 3;
    static constexpr int kMaxSegments = 65536;

    // Dosyadaki her sayının (koordinat, ölçü değeri, etiket ofseti) mutlak üst sınırı.
    // Yalnızca "float'a sığar" denetimi YETMİYOR (2026-10-08, fuzz ile ölçüldü): 1e30
    // gibi bir koordinat ilk karede (dx*dx) taşıyıp NaN üretiyor, NaN geometri kayda
    // `null` olarak yazılıyor ve uygulamanın KENDİ kaydı bir sonraki açılışta
    // reddediliyordu. 1e9'a kadar fuzz NaN üretmedi; gerçek bir çizim bunun çok
    // altında kalır (1e7'de float çözünürlüğü zaten ~1 birim), yani meşru bir dosya
    // bu sınıra takılmaz.
    static constexpr double kMaxMagnitude = 1e9;
};

#endif // SIMPLE_SKETCH_JSONSERIALIZER_H
