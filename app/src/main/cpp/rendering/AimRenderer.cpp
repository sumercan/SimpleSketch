#include "AimRenderer.h"
#include "Text7SegmentRenderer.h"
#include <cmath>

void AimRenderer::line(std::vector<float>& v, double x1, double y1, double x2, double y2) {
    v.insert(v.end(), {(float)x1, (float)y1, 0.f, 1.f, 1.f, 0.f, 0.f, 0.f, (float)x2, (float)y2, 0.f, 1.f, 1.f, 0.f, 0.f, 0.f});
}

void AimRenderer::square(std::vector<float>& v, double x, double y, double s) {
    line(v, x - s, y - s, x + s, y - s); line(v, x + s, y - s, x + s, y + s);
    line(v, x + s, y + s, x - s, y + s); line(v, x - s, y + s, x - s, y - s);
}

void AimRenderer::cross(std::vector<float>& v, double x, double y, double zoom) {
    const double a = 2.0 / zoom, b = 11.0 / zoom;
    line(v, x - b, y, x - a, y); line(v, x + a, y, x + b, y);
    line(v, x, y - b, x, y - a); line(v, x, y + a, x, y + b);
}

void AimRenderer::draw(GLuint shaderProgram, const std::vector<float>& v, float widthScale) {
    if (v.empty()) return;
    // Önceki çizimden kalan ayar (nokta, seçili, yeşil) rengi bozmasın.
    for (const char* u : {"isPoint", "uIsSelected", "uIsConstrained", "uIsConstruction"})
        glUniform1i(glGetUniformLocation(shaderProgram, u), 0);
    const float w = Text7SegmentRenderer::strokeWidth();
    Text7SegmentRenderer::strokeWidth() = w * widthScale;
    Text7SegmentRenderer::drawTempLines(v.data(), (int)(v.size() / 8), 8);
    Text7SegmentRenderer::strokeWidth() = w;
}

void AimRenderer::target(GLuint shaderProgram, ShapeBox* box, const AimTarget& t, double zoom, const float view[4]) {
    std::vector<float> v;
    const auto curve = [&](double cx, double cy, double rx, double ry, double from, double sweep) {
        constexpr int N = 96;
        for (int i = 0; i < N; ++i) {
            const double a = from + sweep * i / N, b = from + sweep * (i + 1) / N;
            line(v, cx + rx * std::cos(a), cy + ry * std::sin(a), cx + rx * std::cos(b), cy + ry * std::sin(b));
        }
    };
    const bool part = t.to > t.from;
    float width = 4.0f;     // şekil çizgisinden (3 birim) biraz kalın: altındakini örter
    switch (t.kind) {
        case AimTarget::SHAPE:
            if (auto* l = dynamic_cast<Line*>(t.shape)) {
                const double a = part ? t.from : 0, b = part ? t.to : 1;
                line(v, l->x1 + (l->x2 - l->x1) * a, l->y1 + (l->y2 - l->y1) * a, l->x1 + (l->x2 - l->x1) * b, l->y1 + (l->y2 - l->y1) * b);
            }
            else if (auto* a = dynamic_cast<Arc*>(t.shape)) curve(a->getCenterX(), a->getCenterY(), a->getRadius(), a->getRadius(), (part && a->body->is_fullCircle() ? 0 : a->getStartAngle()) + (part ? t.from : 0), part ? t.to - t.from : a->getSweepAngle());
            else if (auto* c = dynamic_cast<Ring*>(t.shape)) curve(c->x, c->y, c->radius, c->radius, part ? t.from : 0, part ? t.to - t.from : 2 * M_PI);
            else if (auto* e = dynamic_cast<Ellipse*>(t.shape)) curve(e->cx, e->cy, e->rx, e->ry, 0, 2 * M_PI);
            else if (auto* p = dynamic_cast<Point*>(t.shape)) { square(v, p->x, p->y, 2.6 / zoom); width = 2.0f; }
            break;
        case AimTarget::GRIP: {
            double x, y;
            if (box->getGripPosition(t.shape, t.part, x, y)) square(v, x, y, 2.6 / zoom);
            width = 2.0f;
            break;
        }
        case AimTarget::ORIGIN: square(v, 0, 0, 2.6 / zoom); width = 2.0f; break;
        case AimTarget::AXIS_X: line(v, view[0], 0, view[2], 0); break;
        case AimTarget::AXIS_Y: line(v, 0, view[1], 0, view[3]); break;
        case AimTarget::CONSTRAINT:
            line(v, t.minX, t.minY, t.maxX, t.minY); line(v, t.maxX, t.minY, t.maxX, t.maxY);
            line(v, t.maxX, t.maxY, t.minX, t.maxY); line(v, t.minX, t.maxY, t.minX, t.minY);
            width = 2.0f;
            break;
        case AimTarget::NOTHING: case AimTarget::FREE: break;
    }
    draw(shaderProgram, v, width);
}
