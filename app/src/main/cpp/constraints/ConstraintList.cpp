#include "ConstraintList.h"
#include "../ShapeBox.h"
#include "../storage/ShapeRepository.h"
#include "../utils/DisplayFormat.h"
#include <sstream>
#include <iomanip>

// ── Şekil adı: "Çizgi 3" gibi. Numara `box->shapes` içindeki 1-tabanlı sıradır —
// şekillerin kullanıcıya görünen bir kimliği yok, çizim sırası en anlaşılır olanı.
static std::string shapeName(const ShapeBox* box, Shape* s) {
    if (!s) return "?";
    int idx = -1;
    for (size_t i = 0; i < box->shapes.size(); ++i)
        if (box->shapes[i] == s) { idx = (int)i + 1; break; }
    const char* kind = "Şekil";
    if (dynamic_cast<Line*>(s))         kind = "Çizgi";
    else if (dynamic_cast<Arc*>(s))     kind = "Yay";
    else if (dynamic_cast<Ring*>(s))    kind = "Daire";
    else if (dynamic_cast<Ellipse*>(s)) kind = "Elips";
    else if (dynamic_cast<Point*>(s))   kind = "Nokta";
    std::ostringstream os;
    os << kind;
    if (idx > 0) os << " " << idx;
    return os.str();
}

static const char* gripName(ShapeType t) {
    switch (t) {
        case START_POINT:       return "başlangıç";
        case END_POINT:         return "bitiş";
        case CENTER_POINT_ARC:
        case CENTER_POINT_RING:
        case CENTER_POINT_ELLIPSE: return "merkez";
        case BODY_POINT:        return "nokta";
        default:                return "";
    }
}

// "Çizgi 2 (bitiş)" — grip'i olan referanslarda hangi ucun kastedildiği önemli.
static std::string shapeGrip(const ShapeBox* box, Shape* s, ShapeType grip) {
    std::string base = shapeName(box, s);
    const char* g = gripName(grip);
    if (g[0] == '\0') return base;
    return base + " (" + g + ")";
}

std::string ConstraintList::gripLabel(const ShapeBox* box, Shape* s, int grip) {
    return shapeGrip(box, s, static_cast<ShapeType>(grip));
}

static std::string axisName(CoincidentMasterCategory c) {
    switch (c) {
        case CMC_ORIGIN: return "Orijin";
        case CMC_AXIS_X: return "X ekseni";
        case CMC_AXIS_Y: return "Y ekseni";
        default:         return "";
    }
}

static std::string num(double v) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(kDisplayDecimals) << v;
    std::string s = os.str();
    // Kuyruktaki sıfırları at: 26.80 → 26.8, 100.00 → 100
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    return s;
}

// Satırın ikon anahtarı + Türkçe adı. iconKey, Kotlin'de R.drawable.ic_<key> olur.
static void typeInfo(const GeometricConstraint& gc, const char*& iconKey, const char*& title) {
    switch (gc.type) {
        case GC_HORIZONTAL:     iconKey = "horizontal";      title = "Yatay";           break;
        case GC_VERTICAL:       iconKey = "vertical";        title = "Dikey";           break;
        case GC_PARALLEL:       iconKey = "parallel";        title = "Paralel";         break;
        case GC_EQUAL_LENGTH:   iconKey = "equal_length";    title = "Eş Uzunluk";      break;
        case GC_TANGENT:        iconKey = "tangent";         title = "Teğet";           break;
        case GC_EQUAL_RADIUS:   iconKey = "equal_radius";    title = "Eş Yarıçap";      break;
        case GC_CONCENTRIC:     iconKey = "concentric";      title = "Eş Merkezli";     break;
        case GC_POINT_ON_SHAPE: iconKey = "point_on_shape";  title = "Nokta Şekil Üzerinde"; break;
        case GC_FIXED_POINT:    iconKey = "fixed_point";     title = "Sabit Nokta";     break;
        case GC_SYMMETRIC:      iconKey = "symmetric";       title = "Simetri";         break;
        case GC_LENGTH:         iconKey = "length";          title = "Uzunluk";         break;
        case GC_RADIUS:         iconKey = "radius";          title = gc.gripA == RX_POINT ? "Yarı Eksen Rx" : gc.gripA == RY_POINT ? "Yarı Eksen Ry" : "Yarıçap"; break;
        case GC_ANGLE:          iconKey = "angle";           title = "Açı";             break;
        case GC_DISTANCE_H:     iconKey = "distance_h";      title = "Yatay Mesafe";    break;
        case GC_DISTANCE_V:     iconKey = "distance_v";      title = "Dikey Mesafe";    break;
        case GC_DISTANCE_DIRECT:iconKey = "distance";        title = "Mesafe";          break;
    }
}

static std::string labelFor(const ShapeBox* box, const GeometricConstraint& gc) {
    const char* iconKey = "coincident";
    const char* title = "Kısıtlama";
    typeInfo(gc, iconKey, title);
    std::ostringstream os;
    os << title;

    // Sayısal değeri olan ölçüler adın hemen yanında değeri de gösterir.
    if (gc.type == GC_LENGTH || gc.type == GC_RADIUS ||
        gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V || gc.type == GC_DISTANCE_DIRECT)
        os << " " << num(gc.value);
    else if (gc.type == GC_ANGLE)
        os << " " << num(gc.value) << "°";

    os << " · ";
    // Grip'e bağlı tipler ucu da yazar; şekle bağlı olanlar yalnızca şekli.
    bool gripBased = (gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V ||
                      gc.type == GC_DISTANCE_DIRECT || gc.type == GC_FIXED_POINT ||
                      gc.type == GC_POINT_ON_SHAPE || gc.type == GC_SYMMETRIC);
    os << (gripBased ? shapeGrip(box, gc.shape, gc.gripA) : shapeName(box, gc.shape));

    if (gc.shapeB) {
        os << " ↔ ";
        // Noktadan ÇİZGİYE dik mesafede ikinci taraf bir GRİP değil, çizginin KENDİSİ.
        bool bIsCurve = (gc.gripB == NONE);
        os << (gripBased && !bIsCurve ? shapeGrip(box, gc.shapeB, gc.gripB)
                                      : shapeName(box, gc.shapeB));
    } else if (gc.type == GC_DISTANCE_H || gc.type == GC_DISTANCE_V ||
               gc.type == GC_DISTANCE_DIRECT || gc.type == GC_ANGLE) {
        std::string ax = axisName(gc.axisRef);
        os << " ↔ " << (ax.empty() ? "Orijin" : ax);
    } else if (gc.type == GC_FIXED_POINT) {
        os << " → (" << num(gc.value) << ", " << num(gc.valueY) << ")";
    }
    // Simetride EKSEN üçüncü bir referans.
    if (gc.type == GC_SYMMETRIC) {
        os << " / eksen: ";
        if (gc.axisShape) os << shapeName(box, gc.axisShape);
        else {
            std::string ax = axisName(gc.axisRef);
            os << (ax.empty() ? "?" : ax);
        }
    }
    return os.str();
}

static std::string labelForGroup(const ShapeBox* box, const CoincidentGroup& g) {
    std::ostringstream os;
    os << "Çakışık";
    std::string pin = axisName(g.pin);
    if (!pin.empty()) os << " (" << pin << ")";
    os << " · ";
    for (size_t i = 0; i < g.members.size(); ++i) {
        if (i) os << " ↔ ";
        os << shapeGrip(box, g.members[i].first, g.members[i].second);
    }
    if (g.members.empty()) os << "—";
    return os.str();
}

// Etiket metni ayırıcı karakterleri İÇEREMEZ (satır biçimi '|' ve '\n' kullanıyor).
// Şekil adları/sayılar bunları üretmez ama savunmacı davranıyoruz: bir gün bir tipe
// serbest metin eklenirse liste sessizce bozulmasın.
static std::string sanitize(std::string s) {
    for (char& c : s) if (c == '|' || c == '\n' || c == '\r') c = ' ';
    return s;
}

std::string ConstraintList::describe(const ShapeBox* box) {
    if (!box) return "";
    std::ostringstream os;
    for (size_t i = 0; i < box->geometricConstraints.size(); ++i) {
        const auto& gc = box->geometricConstraints[i];
        const char* iconKey = "coincident";
        const char* title = "Kısıtlama";
        typeInfo(gc, iconKey, title);
        os << "G|" << i << "|" << iconKey << "|" << sanitize(labelFor(box, gc))
           << "|" << (gc.hidden ? 1 : 0) << "\n";
    }
    for (size_t i = 0; i < box->coincidentGroups.size(); ++i) {
        const auto& g = box->coincidentGroups[i];
        os << "C|" << i << "|coincident|" << sanitize(labelForGroup(box, g))
           << "|" << (g.hidden ? 1 : 0) << "\n";
    }
    return os.str();
}

bool ConstraintList::setHidden(ShapeBox* box, char kind, int index, bool hidden) {
    if (!box || index < 0) return false;
    if (kind == 'G') {
        if (index >= (int)box->geometricConstraints.size()) return false;
        box->geometricConstraints[index].hidden = hidden;
        return true;
    }
    if (kind == 'C') {
        if (index >= (int)box->coincidentGroups.size()) return false;
        box->coincidentGroups[index].hidden = hidden;
        return true;
    }
    return false;
}

bool ConstraintList::removeAt(ShapeBox* box, char kind, int index) {
    if (!box || index < 0) return false;
    // Silme mevcut cephe metotlarına devredilir: onlar geçmişi (pushState) ve
    // tam-kısıtlılık bayraklarını da güncelliyor — burada elle vektörden silmek
    // o iki adımı atlardı.
    if (kind == 'G') return box->removeGeometricConstraintAt(index);
    if (kind == 'C') return box->removeCoincidentGroupAt(index);
    return false;
}

bool ConstraintList::selectShapesOf(ShapeBox* box, char kind, int index) {
    if (!box || index < 0) return false;
    box->clearAllSelections();
    auto pick = [&](Shape* s) { ShapeRepository::selectWholeShape(s); };
    if (kind == 'G') {
        if (index >= (int)box->geometricConstraints.size()) return false;
        const auto& gc = box->geometricConstraints[index];
        pick(gc.shape); pick(gc.shapeB); pick(gc.axisShape);
        return true;
    }
    if (kind == 'C') {
        if (index >= (int)box->coincidentGroups.size()) return false;
        for (const auto& m : box->coincidentGroups[index].members) pick(m.first);
        return true;
    }
    return false;
}

void ConstraintList::setAllHidden(ShapeBox* box, bool hidden) {
    if (!box) return;
    for (auto& gc : box->geometricConstraints) gc.hidden = hidden;
    for (auto& g : box->coincidentGroups)      g.hidden = hidden;
}
