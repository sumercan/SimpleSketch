#ifndef SIMPLE_SKETCH_CONSTRAINTRENDERER_H
#define SIMPLE_SKETCH_CONSTRAINTRENDERER_H

#include "../ShapeBox.h"
#include <GLES3/gl3.h>

class ConstraintRenderer {
public:
    // view: ekranda görünen dünya dikdörtgeni (minX, minY, maxX, maxY) — ölçü etiketleri
    // ekran dışına itilmesin diye (bkz. DimensionLabelLayout). nullptr: bilinmiyor.
    static void drawConstraints(ShapeBox* box, float zoomLevel, GLuint shaderProgram,
                                const float* view = nullptr);
    // Tek simge çizimleri — kısıt çiziminde ve snap önizlemesinde (2026-11-17) AYNI görünüm.
    static void drawCoincidentIcon(float x, float y, float zoomLevel);
    static void drawHVIcon(bool horizontal, float cx, float cy, float zoomLevel);
    static void drawTangentIcon(float x, float y, float zoomLevel);
    static void drawPointOnShapeIcon(float x, float y, float zoomLevel);
};

#endif // SIMPLE_SKETCH_CONSTRAINTRENDERER_H
