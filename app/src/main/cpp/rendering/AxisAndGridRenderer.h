#ifndef SIMPLE_SKETCH_AXISANDGRIDRENDERER_H
#define SIMPLE_SKETCH_AXISANDGRIDRENDERER_H

#include <GLES3/gl3.h>

// X/Y eksen çizgileri ve orijin noktası. GL kaynakları (VAO/VBO) çağıranda
// (GLESRenderer) durur; bu sınıf yalnızca onları kurar ve çizer.
class AxisAndGridRenderer {
public:
    // Eski kaynakları temizleyip yeniden oluşturur (GL context yenilendiğinde de güvenli).
    static void setup(GLuint& axisVAO, GLuint& axisVBO, GLuint& originVAO, GLuint& originVBO);

    static void draw(GLuint shaderProgram, GLuint axisVAO, GLuint originVAO,
                     bool axisXSelected, bool axisYSelected, bool originSelected,
                     float unitsToPixels, float shapeThickness);

    // Görünür dünya bölgesine (kamera + zoom'a göre) uyarlanan ızgara çizgileri.
    // Eksenlerin AKSİNE her karede yeniden üretilir (kamera hareket ettikçe/zoom
    // değiştikçe hangi çizgilerin görünür olduğu değişir) — Kutu Seçimi önizlemesiyle
    // aynı "geçici VAO/VBO" deseni (bkz. GLESRenderer::drawBoxSelectPreview).
    static void drawGrid(GLuint shaderProgram, float camX, float camY,
                         float viewWidth, float viewHeight, float zoomLevel);
};

#endif // SIMPLE_SKETCH_AXISANDGRIDRENDERER_H
