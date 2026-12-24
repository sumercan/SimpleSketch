#ifndef SIMPLE_SKETCH_TEXT7SEGMENTRENDERER_H
#define SIMPLE_SKETCH_TEXT7SEGMENTRENDERER_H

#include <GLES3/gl3.h>
#include "../utils/DisplayFormat.h"

class Text7SegmentRenderer {
public:
    // Ölçü / kısıt çizgisinin dünya birimi cinsinden kalınlığı; render() her karede yazar.
    static float& strokeWidth() { static float w = 0.0f; return w; }
    // Verilen doğru parçalarını (köşe çiftleri, 8 float) strokeWidth kalınlığında dikdörtgen olarak çizer. GL_LINES
    // DEĞİL: onun kalınlığı 1 pikselde kalıyordu, telefonda ölçüler zor okunuyordu (kullanıcı, 2026-12-22).
    static void drawTempLines(const float* verts, int vertCount, int floatsPerVertex = 8);
    static void drawDigit(char c, float originX, float originY, float w, float h,
                          float r, float g, float b);
    // Ölçü etiketi. `maxDecimals` haneye YUVARLAR ama SONDAKİ SIFIRLARI ATAR:
    // 26.78 → "26.78", 26.80 → "26.8", 60.00 → "60".
    //
    // HANE SAYISI TEK KAYNAKTAN: `kDisplayDecimals` (utils/DisplayFormat.h).
    // Etiket eskiden TEK ondalık haneyle çiziliyordu, yani 26.78 ekranda "26.8"
    // görünüyordu; kullanıcı ölçüsünü "26.8" sanıp köşe koordinatında 13.39 görüyor
    // ve aradaki farkı ÇÖZÜCÜ HATASI zannediyordu (2026-09-02 bildirimi). Ders:
    // gösterim yerleri arasındaki hane FARKI tek başına bir hata sınıfı — bu yüzden
    // dördü de aynı sabitten besleniyor.
    //
    // Sondaki sıfırlar atıldığı için hane sayısını artırmak etiketi ŞİŞİRMEZ:
    // 60.000 → "60", 12.500 → "12.5", yalnızca gerçekten üç haneli olan değer
    // üç hane gösterir.
    static void formatNumber(char* buf, unsigned bufSize, float value,
                             int maxDecimals = kDisplayDecimals);
    static void drawNumber(float value, float centerX, float centerY, float charW, float charH,
                           float r, float g, float b, int maxDecimals = kDisplayDecimals);
    // Rakamlar + '.' + 'x' (çarpı) + '*' (DERECE işareti olarak çizilir). Pah
    // etiketi "15.0x30*" → ekranda "15.0 x 30°" olarak okunur.
    static void drawString(const char* text, float centerX, float centerY,
                           float charW, float charH, float r, float g, float b);
    // drawString'in o metne vereceği toplam genişlik (yerleşim/çakışma hesabı için).
    static float textWidth(const char* text, float charW);
};

#endif // SIMPLE_SKETCH_TEXT7SEGMENTRENDERER_H
