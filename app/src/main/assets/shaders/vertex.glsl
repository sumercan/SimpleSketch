#version 300 es
// highp ŞART: konumlar mm cinsinden dünya koordinatı. mediump'ı 16 bit işleyen GPU'da 512 mm civarında adım 0,5 mm,
// 65504 üstü (eksen çizgilerinin 1e5'lik uçları) sonsuz olurdu.
precision highp float;
precision lowp int;
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;
layout (location = 2) in vec2 aNormal; // Genişleme yönü (nx, ny)

uniform mat4 model; // Döndürme/hareket matrisi - model
uniform mat4 view; // Görünüm matrisi
uniform mat4 projection; // En-boy oranı düzeltme matrisi

uniform float uZoomLevel;
uniform float uThickness; // Çizgi kalınlığı, nokta kalınlığı için de kullanıyoruz
uniform float uUnitsToPixels;
uniform int  isPoint; // Nokta mı çiziyoruz çizgi mi
uniform int uIsSelected; // Seçim durumu
uniform int uIsConstrained; // Şekil tam kısıtlı mı (FreeCAD'deki gibi yeşil)
uniform int uIsConstruction; // Yardımcı (construction) geometri mi (FreeCAD'deki gibi mavi)
uniform int uIsDerivedPoint; // Türetilmiş kesişim noktası mı (içi BOŞ halka çizilir)

out vec3 vColor; // Fragment shader'a göndermek için

void main() {
    vec3 position = aPos;
    if (isPoint == 0) {
        // Çizgiyi dünya koordinatında, projeksiyondan ÖNCE genişletiyoruz
        // nx, ny yönünde (thickness/2) kadar kaydır.
        position.xy += aNormal * ((uThickness / 2.0)/uZoomLevel);
    }

    gl_Position = projection * view * vec4(position, 1.0);

    if (isPoint == 1) {
        // NOKTA BOYUTU HESABI:
        // uThickness (Dünya birimi) * unitsToPixels (Birim başı piksel)
        // zoomLevel ile ÇARPIYORUZ çünkü viewMatrix dünyayı büyütürken
        // gl_PointSize'ın bundan haberi olmaz. Biz manuel büyütmeliyiz.
        //
        // Türetilmiş nokta biraz DAHA BÜYÜK: içi boş halkanın deliği okunabilsin.
        // Tipik telefonda taban boyut ~9-10 piksel (200 birimlik dünya, 1080 piksel
        // genişlik); 1.45 katı olmadan delik alpha yumuşatmasında kayboluyor.
        float derivedScale = (uIsDerivedPoint == 1) ? 1.45 : 1.0;
        gl_PointSize = uThickness * uUnitsToPixels * 1.75 * derivedScale;
    }

    if (uIsSelected == 1) {
        vColor = vec3(1.0, 0.5, 0.0); // Seçiliyse Turuncu
    } else if (uIsConstruction == 1) {
        // YARDIMCI geometri kısıtlılık testinden ÖNCE gelir: tam kısıtlı yardımcı
        // şekiller eskiden ana şekillerle AYNI yeşile dönüyordu ve ikisi
        // karışıyordu (kullanıcı bildirimi 2026-09-03). Artık yardımcı geometri
        // her durumda MAVİ ailesinde kalır, kısıtlılığı TON'la anlatılır:
        //   serbest      -> açık mavi
        //   tam kısıtlı  -> koyu mavi
        // Koyu ton arka planla (0.1, 0.2, 0.3) yarışmayacak kadar açık tutuldu;
        // daha koyusu bu zeminde okunmuyor.
        if (uIsConstrained == 1) {
            vColor = vec3(0.0, 0.28, 0.85); // Tam kısıtlı yardımcı: Koyu Mavi
        } else {
            vColor = vec3(0.2, 0.4, 1.0);   // Yardımcı (construction): Mavi (FreeCAD)
        }
    } else if (uIsConstrained == 1) {
        vColor = vec3(0.0, 0.6, 0.0); // Tam kısıtlıysa Yeşil (FreeCAD)
    } else {
        vColor = aColor; // Değilse orijinal Vertex rengi
    }
}