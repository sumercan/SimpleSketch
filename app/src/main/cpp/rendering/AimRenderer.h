#pragma once
#include "../core/ModeDispatcher.h"
#include <vector>

// Parmak modunun ekrandaki izi (sarı): artı ve artının altındaki, kaldırınca seçilecek şey.
struct AimRenderer {
    static void line(std::vector<float>& v, double x1, double y1, double x2, double y2);
    static void square(std::vector<float>& v, double x, double y, double half);
    static void cross(std::vector<float>& v, double x, double y, double zoom);      // ortası boş: altı görünür
    static void draw(GLuint shaderProgram, const std::vector<float>& v, float widthScale = 1.0f);
    // [view]: görünen dünya {minX, minY, maxX, maxY}
    static void target(GLuint shaderProgram, ShapeBox* box, const AimTarget& t, double zoom, const float view[4]);
};
