#include "ModeDispatcher.h"
#include "GLES_Renderer.h"
#include "../storage/ShapeRepository.h"
#include "../editing/TrimTool.h"
#include <cmath>

namespace {
template <class... T> bool isAny(Shape* s) { return (dynamic_cast<T*>(s) || ...); }
}

AimTarget ModeDispatcher::aimTarget(GLESRenderer* r, float x, float y) {
    const float tol = 5.0f * r->pickScale / r->zoomLevel;
    AimTarget t;
    const auto shape = [&](Shape* s) { if (s) { t.kind = AimTarget::SHAPE; t.shape = s; } return s != nullptr; };
    const auto body = [&](const std::function<bool(Shape*, ShapeType)>& accept) -> Shape* {
        const SelectionResult c = findNearestBodyHit(r, x, y, tol, [&](const SelectionResult& k) { return accept(k.bShape->parent, k.bShape->shape_type); });
        return c.bShape ? c.bShape->parent : nullptr;
    };
    const auto grip = [&] {
        bool bodyOnly = false;
        const SelectionResult g = findNearestGripSkippingBodies(r, x, y, tol, bodyOnly);
        if (!g.bShape || !g.bShape->parent) return false;
        t.kind = AimTarget::GRIP; t.shape = g.bShape->parent; t.part = g.bShape->shape_type;
        return true;
    };
    const auto axes = [&](bool origin) {
        if (origin && std::hypot(x, y) <= tol) t.kind = AimTarget::ORIGIN;
        else if (std::fabs(y) <= tol) t.kind = AimTarget::AXIS_X;
        else if (std::fabs(x) <= tol) t.kind = AimTarget::AXIS_Y;
        return t.kind != AimTarget::NOTHING;
    };
    const auto any = [](Shape*, ShapeType) { return true; };
    const auto curve = [](Shape* s, ShapeType) { return s->getIntersectionData().category != CAT_POINT; };
    const auto copyable = [](Shape* s, ShapeType) { return isAny<Point, Line, Arc, Ring>(s); };
    // Döndür / Ölçekle: ikinci adımda şeklin gövdesi seçimi iptal eder, gerisi dönme noktasıdır.
    const auto pivot = [&](Shape* first, bool origin) {
        const ShapeType p = first->hitTest(x, y, tol).part;
        if (p == BODY_POINT || p == BODY_LINE || p == BODY_ARC || p == BODY_RING || p == BODY_ELLIPSE) { shape(first); return; }
        if (grip()) return;
        t.kind = origin && std::hypot(x, y) <= tol ? AimTarget::ORIGIN : AimTarget::FREE;
    };

    switch (r->currentMode) {
        case SELECT: {
            const SelectionResult c = ShapeRepository::shapeAt(r->box, x, y, tol);
            if (!c.bShape || !shape(c.bShape->parent)) break;
            if (c.part != BODY_POINT && c.part != BODY_LINE && c.part != BODY_ARC && c.part != BODY_RING && c.part != BODY_ELLIPSE) {
                t.kind = AimTarget::GRIP; t.part = c.part;
            }
            break;
        }
        case INTERSECTION: case FILLET: shape(body(curve)); break;
        case HORIZONTAL: case VERTICAL: case PARALLEL: case EQUAL_LENGTH: case TANGENT: case EQUAL_RADIUS: case CONCENTRIC: {
            const SelectionResult c = r->box->findShapeNearestBody(x, y, tol);
            Shape* s = c.bShape ? c.bShape->parent : nullptr;
            if (!s) break;
            const bool circle = isAny<Arc, Ring>(s), line = isAny<Line>(s);
            const DrawMode m = r->currentMode;
            if (m == EQUAL_RADIUS || m == CONCENTRIC ? circle : line || (circle && (m == TANGENT || m == EQUAL_LENGTH))) shape(s);
            break;
        }
        case COINCIDENT: if (!grip()) axes(true); break;
        case POINT_ON_SHAPE:
            if (grip()) break;
            if (Shape* first = r->coincidentFirstShape)
                if (shape(body([first](Shape* s, ShapeType p) { return (p == BODY_LINE || p == BODY_ARC || p == BODY_RING) && s != first; }))) break;
            axes(true);
            break;
        case FIXED_POINT: grip(); break;
        case LENGTH: {
            if (grip()) break;
            Shape* l = body([](Shape*, ShapeType p) { return p == BODY_LINE; });
            if (l && l != r->dimFirstShape) shape(l);
            else if (r->dimFirstShape) axes(true);
            break;
        }
        case RADIUS: shape(body([](Shape* s, ShapeType) { return isAny<Arc, Ring, Ellipse>(s); })); break;
        case DISTANCE_H: case DISTANCE_V: if (!grip() && r->dimFirstShape) axes(true); break;
        case ANGLE: {
            Shape* s = body([](Shape* k, ShapeType p) {
                auto* l = dynamic_cast<Line*>(k);
                return (p == BODY_LINE || p == BODY_ARC) && !(l && l->isChamferEdge);
            });
            if (s) { if (!r->angleFirstShape || !isAny<Arc>(s)) shape(s); }
            else if (r->angleFirstShape) axes(false);
            break;
        }
        case TRIM: if (shape(resolveTrimTarget(r, x, y))) TrimTool::goneSpan(r->box, t.shape, x, y, t.from, t.to); break;
        case EXTEND: shape(resolveExtendTarget(r, x, y)); break;
        case CHAMFER: shape(body([](Shape* s, ShapeType) { return isAny<Line>(s); })); break;
        case OFFSET: shape(body([](Shape* s, ShapeType) { return isAny<Line, Arc, Ring>(s); })); break;
        case MIRROR: {
            Shape* s = body(any);
            if (!r->mirrorFirstShape) { if (s && copyable(s, NONE)) shape(s); }
            else if (s) { if (isAny<Line>(s)) shape(s); }
            else axes(false);
            break;
        }
        case SYMMETRIC: {
            if (!r->symSecondShape) { grip(); break; }
            // Üst üste uçlarda ikinci seçimin üstüne yeniden dokunmak sıradaki uca geçer.
            if (grip()) {
                const auto same = ShapeRepository::gripsAtSamePoint(r->box, t.shape, t.part, tol);
                if (same.size() >= 2)
                    for (const auto& c : same) if (c.bShape->parent == r->symSecondShape && c.part == r->symSecondGrip) return t;
                t = AimTarget();
            }
            Shape* s = body(any);
            if (s && isAny<Line>(s)) shape(s); else axes(false);
            break;
        }
        case ARRAY:
            if (!r->arrayFirstShape) shape(body(copyable));
            else if (r->arrayFirstShape->hitTest(x, y, tol).part != NONE) shape(r->arrayFirstShape);
            else t.kind = AimTarget::FREE;
            break;
        case ROTATE: if (r->rotateFirstShape) pivot(r->rotateFirstShape, true); else shape(body(copyable)); break;
        case SCALE:  if (r->scaleFirstShape) pivot(r->scaleFirstShape, false); else shape(body(copyable)); break;
        case DELETE_CONSTRAINT: findConstraintAt(r, x, y, t); break;
        default: break;      // DRAW: DrawingManager::aim; BOX_SELECT artı kullanmaz (sürükleme)
    }
    return t;
}
