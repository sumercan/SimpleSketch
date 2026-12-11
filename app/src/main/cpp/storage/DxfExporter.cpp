#include "DxfExporter.h"
#include "../ShapeBox.h"
#include <cmath>
#include <cstdio>
#include <set>
#include <sstream>

namespace {
std::string num(double v) {
    if (v == 0.0) v = 0.0;   // -0 yazma
    char buf[40]; snprintf(buf, sizeof buf, "%.17g", v);
    return buf;
}
void pair(std::ostringstream& o, int code, const std::string& v) { o << code << "\n" << v << "\n"; }
void pair(std::ostringstream& o, int code, double v) { pair(o, code, num(v)); }
double deg(double rad) {
    double d = rad * 180.0 / M_PI;
    d = std::fmod(d, 360.0); if (d < 0) d += 360.0;
    return d;
}
}

std::string DxfExporter::toDxf(const ShapeBox* box) {
    std::ostringstream o;
    std::set<const Shape*> derived;   // kesişim noktaları: türetilmiş, çizimin parçası değil
    for (const auto& rec : box->intersectionRecords) for (const Point* p : rec.resultPoints) derived.insert(p);

    pair(o, 0, "SECTION"); pair(o, 2, "HEADER");
    pair(o, 9, "$ACADVER"); pair(o, 1, "AC1009");
    pair(o, 9, "$MEASUREMENT"); pair(o, 70, "1");   // metrik
    pair(o, 0, "ENDSEC");
    pair(o, 0, "SECTION"); pair(o, 2, "ENTITIES");
    const std::string layer = "0";
    for (const Shape* s : box->shapes) {
        if (!s || s->isConstruction) continue;
        if (auto* l = dynamic_cast<const Line*>(s)) {
            pair(o, 0, "LINE"); pair(o, 8, layer);
            pair(o, 10, l->x1); pair(o, 20, l->y1); pair(o, 30, 0.0);
            pair(o, 11, l->x2); pair(o, 21, l->y2); pair(o, 31, 0.0);
        } else if (auto* a = dynamic_cast<const Arc*>(s)) {
            const IntersectionData d = a->getIntersectionData();
            if (std::fabs(d.arc.sweepAngle) >= 2 * M_PI - 1e-12) {
                pair(o, 0, "CIRCLE"); pair(o, 8, layer);
                pair(o, 10, d.arc.cx); pair(o, 20, d.arc.cy); pair(o, 30, 0.0); pair(o, 40, d.arc.radius);
            } else {
                // CCW: başlangıç → başlangıç + süpürme (süpürme negatifse uçlar yer değiştirir)
                double a0 = d.arc.startAngle, a1 = d.arc.startAngle + d.arc.sweepAngle;
                if (d.arc.sweepAngle < 0) std::swap(a0, a1);
                pair(o, 0, "ARC"); pair(o, 8, layer);
                pair(o, 10, d.arc.cx); pair(o, 20, d.arc.cy); pair(o, 30, 0.0); pair(o, 40, d.arc.radius);
                pair(o, 50, deg(a0)); pair(o, 51, deg(a1));
            }
        } else if (auto* r = dynamic_cast<const Ring*>(s)) {
            pair(o, 0, "CIRCLE"); pair(o, 8, layer);
            pair(o, 10, r->x); pair(o, 20, r->y); pair(o, 30, 0.0); pair(o, 40, r->radius);
        } else if (auto* e = dynamic_cast<const Ellipse*>(s)) {
            // Kiriş hatası h ≈ R θ²/8 ≤ tol, R = max eğrilik yarıçapı (max(a,b)²/min(a,b)).
            const double a = std::max(e->rx, e->ry), b = std::max(std::min(e->rx, e->ry), 1e-12);
            const double R = a * a / b;
            const int n = std::max(16, (int)std::ceil(2 * M_PI / std::sqrt(8 * kEllipseChordTol / R)));
            pair(o, 0, "POLYLINE"); pair(o, 8, layer); pair(o, 66, "1"); pair(o, 70, "1");   // kapalı
            pair(o, 10, 0.0); pair(o, 20, 0.0); pair(o, 30, 0.0);
            for (int i = 0; i < n; ++i) {
                const double t = 2 * M_PI * i / n;
                pair(o, 0, "VERTEX"); pair(o, 8, layer);
                pair(o, 10, e->cx + e->rx * std::cos(t)); pair(o, 20, e->cy + e->ry * std::sin(t)); pair(o, 30, 0.0);
            }
            pair(o, 0, "SEQEND"); pair(o, 8, layer);
        } else if (auto* p = dynamic_cast<const Point*>(s)) {
            if (derived.count(p)) continue;
            pair(o, 0, "POINT"); pair(o, 8, layer);
            pair(o, 10, p->x); pair(o, 20, p->y); pair(o, 30, 0.0);
        }
    }
    pair(o, 0, "ENDSEC");
    pair(o, 0, "EOF");
    return o.str();
}
