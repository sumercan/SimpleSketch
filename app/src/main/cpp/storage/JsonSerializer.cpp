#include "JsonSerializer.h"
#include "ShapeRepository.h"
#include "../constraints/types/CoincidentConstraint.h"
#include "../ShapeBox.h"
#include "../external/json.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

using json = nlohmann::json;


// ShapeType ↔ string yardımcıları (JSON serialize için)
static std::string masterCategoryToString(CoincidentMasterCategory cat) {
    switch (cat) {
        case CMC_ORIGIN: return "ORIGIN";
        case CMC_AXIS_X: return "AXIS_X";
        case CMC_AXIS_Y: return "AXIS_Y";
        default:         return "GRIP";
    }
}

static CoincidentMasterCategory stringToMasterCategory(const std::string& s) {
    if (s == "ORIGIN") return CMC_ORIGIN;
    if (s == "AXIS_X") return CMC_AXIS_X;
    if (s == "AXIS_Y") return CMC_AXIS_Y;
    return CMC_GRIP;
}

static std::string shapeTypeToString(ShapeType t) {
    switch (t) {
        case START_POINT:       return "START_POINT";
        case END_POINT:         return "END_POINT";
        case CENTER_POINT_ARC:  return "CENTER_POINT_ARC";
        case CENTER_POINT_RING: return "CENTER_POINT_RING";
        case BODY_POINT:        return "BODY_POINT";
        case CENTER_POINT_ELLIPSE: return "CENTER_POINT_ELLIPSE";
        case RX_POINT:          return "RX_POINT";
        case RY_POINT:          return "RY_POINT";
        default:                return "NONE";
    }
}

static ShapeType stringToShapeType(const std::string& s) {
    if (s == "START_POINT")       return START_POINT;
    if (s == "END_POINT")         return END_POINT;
    if (s == "CENTER_POINT_ARC")  return CENTER_POINT_ARC;
    if (s == "CENTER_POINT_RING") return CENTER_POINT_RING;
    if (s == "BODY_POINT")        return BODY_POINT;
    if (s == "CENTER_POINT_ELLIPSE") return CENTER_POINT_ELLIPSE;
    if (s == "RX_POINT")          return RX_POINT;
    if (s == "RY_POINT")          return RY_POINT;
    return NONE;
}

std::string JsonSerializer::save(ShapeBox* box) {
    std::vector<Shape*> baseShapes;
    for (auto* s : box->shapes) {
        bool isIntPt = false;
        for (const auto& rec : box->intersectionRecords) {
            for (auto* pt : rec.resultPoints) {
                if (pt == s) { isIntPt = true; break; }
            }
            if (isIntPt) break;
        }
        if (!isIntPt) baseShapes.push_back(s);
    }

    json shapesArr = json::array();
    for (auto* s : baseShapes) shapesArr.push_back(s->toJson());

    json intersArr = json::array();
    for (const auto& rec : box->intersectionRecords) {
        auto itA = std::find(baseShapes.begin(), baseShapes.end(), rec.shapeA);
        auto itB = std::find(baseShapes.begin(), baseShapes.end(), rec.shapeB);
        if (itA != baseShapes.end() && itB != baseShapes.end()) {
            int idxA = (int)std::distance(baseShapes.begin(), itA);
            int idxB = (int)std::distance(baseShapes.begin(), itB);
            intersArr.push_back(json::array({idxA, idxB}));
        }
    }

    json coincidentArr = json::array();
    for (const auto& g : box->coincidentGroups) {
        json groupObj;
        groupObj["pin"] = masterCategoryToString(g.pin);
        json membersArr = json::array();
        for (const auto& m : g.members) {
            auto it = std::find(baseShapes.begin(), baseShapes.end(), m.first);
            if (it == baseShapes.end()) continue;
            int idx = (int)std::distance(baseShapes.begin(), it);
            json memberObj;
            memberObj["index"] = idx;
            memberObj["type"]  = shapeTypeToString(m.second);
            membersArr.push_back(memberObj);
        }
        if (!membersArr.empty()) {
            groupObj["members"] = membersArr;
            // Kısıtlama Listesi'nden tek tek gizleme (yalnızca GÖRSEL).
            if (g.hidden) groupObj["hidden"] = true;
            if (g.pinned) groupObj["pinned"] = true;
            if (g.bulkHidden) groupObj["bulkHidden"] = true;
            // Sivri çizgi–yay ekleminin kesişim tarafı (bkz. CoincidentGroup::rootSide).
            if (g.rootSide) groupObj["rootSide"] = g.rootSide;
            coincidentArr.push_back(groupObj);
        }
    }

    json geometricArr = json::array();
    for (const auto& gc : box->geometricConstraints) {
        auto it = std::find(baseShapes.begin(), baseShapes.end(), gc.shape);
        if (it == baseShapes.end()) continue;
        int idx = (int)std::distance(baseShapes.begin(), it);
        json gcObj;
        gcObj["index"] = idx;
        switch (gc.type) {
            case GC_HORIZONTAL:      gcObj["type"] = "horizontal";      break;
            case GC_VERTICAL:        gcObj["type"] = "vertical";        break;
            case GC_PARALLEL:        gcObj["type"] = "parallel";        break;
            case GC_EQUAL_LENGTH:    gcObj["type"] = "equal_length";    break;
            case GC_TANGENT:         gcObj["type"] = "tangent";         break;
            case GC_LENGTH:          gcObj["type"] = "length";          break;
            case GC_RADIUS:          gcObj["type"] = "radius";          break;
            case GC_DISTANCE_H:      gcObj["type"] = "distance_h";      break;
            case GC_DISTANCE_V:      gcObj["type"] = "distance_v";      break;
            case GC_DISTANCE_DIRECT: gcObj["type"] = "distance_direct"; break;
            case GC_ANGLE:           gcObj["type"] = "angle";           break;
            case GC_POINT_ON_SHAPE:  gcObj["type"] = "point_on_shape";  break;
            case GC_EQUAL_RADIUS:    gcObj["type"] = "equal_radius";    break;
            case GC_CONCENTRIC:      gcObj["type"] = "concentric";      break;
            case GC_FIXED_POINT:     gcObj["type"] = "fixed_point";     break;
            case GC_SYMMETRIC:       gcObj["type"] = "symmetric";       break;
        }
        if (gc.shapeB) {
            auto itB = std::find(baseShapes.begin(), baseShapes.end(), gc.shapeB);
            // shapeB kaydedilmeyen bir şekilse (ör. kesişim noktası) kısıtlamanın
            // TAMAMI atlanır. indexB'siz kaydedilirse yüklemede shapeB=nullptr olur;
            // bu ise "B tarafı ORİJİN" anlamına gelen ayrı bir durumdur (bkz.
            // GC_DISTANCE_* residual'ları: shapeB yoksa mesafe orijine ölçülür).
            if (itB == baseShapes.end()) continue;
            gcObj["indexB"] = (int)std::distance(baseShapes.begin(), itB);
        }
        if (gc.gripA != NONE) gcObj["gripA"] = shapeTypeToString(gc.gripA);
        if (gc.gripB != NONE) gcObj["gripB"] = shapeTypeToString(gc.gripB);
        if (gc.type == GC_LENGTH || gc.type == GC_RADIUS || gc.type == GC_DISTANCE_H ||
            gc.type == GC_DISTANCE_V || gc.type == GC_DISTANCE_DIRECT || gc.type == GC_ANGLE ||
            gc.type == GC_FIXED_POINT) {
            gcObj["value"] = gc.value;
        }
        if (gc.type == GC_FIXED_POINT) gcObj["valueY"] = gc.valueY;
        // axisRef GC_ANGLE'da açının referans ekseni, GC_DISTANCE_*'ta ise (shapeB yoksa)
        // ölçünün orijine mi yoksa bir EKSENE mi verildiğini söyler — ikisi de kaydedilmeli.
        if (gc.type == GC_ANGLE || gc.type == GC_DISTANCE_H ||
            gc.type == GC_DISTANCE_V || gc.type == GC_DISTANCE_DIRECT)
            gcObj["axisRef"] = masterCategoryToString(gc.axisRef);
        // GC_SYMMETRIC'in ÜÇÜNCÜ referansı: eksen ya bir şekildir (indexAxis) ya da
        // X/Y eksenidir (axisRef). shapeB'deki kuralın aynısı geçerli — eksen şekli
        // kaydedilmeyen bir şekilse kısıtlamanın TAMAMI atlanır, yoksa yüklemede
        // ekseni olmayan (dolayısıyla çözülemeyen) bir simetri kalırdı.
        if (gc.type == GC_SYMMETRIC) {
            gcObj["axisRef"] = masterCategoryToString(gc.axisRef);
            if (gc.axisShape) {
                auto itAx = std::find(baseShapes.begin(), baseShapes.end(), gc.axisShape);
                if (itAx == baseShapes.end()) continue;
                gcObj["indexAxis"] = (int)std::distance(baseShapes.begin(), itAx);
            }
        }
        // Ölçü etiketinin kullanıcı tarafından sürüklenerek özelleştirilmiş konumu
        // (bkz. ConstraintTypes.h) — yalnızca özelleştirildiyse kaydedilir.
        if (gc.labelOffsetCustom) gcObj["labelOffset"] = gc.labelOffset;
        // Mesafe ölçüsünün TARAFI (bkz. GeometricConstraint::sideSign). Kaydedilmezse
        // yüklemeden sonra kısıtlama eski MUTLAK DEĞERLİ davranışa düşer ve şekil
        // sürüklemeyle ekseni geçebilir hale gelirdi — yani hata kaydet/yükle turundan
        // sonra geri gelirdi.
        if (gc.sideSign != 0.0f) gcObj["sideSign"] = gc.sideSign;
        if (gc.type == GC_ANGLE && gc.angleView >= 0) gcObj["angleView"] = gc.angleView;
        if (gc.type == GC_ANGLE && gc.angleEnds >= 0) gcObj["angleEnds"] = gc.angleEnds;
        // Kısıtlama Listesi'nden tek tek gizleme — yalnızca GÖRSEL ama kullanıcının
        // bilinçli tercihi, projeyle birlikte saklanır.
        if (gc.hidden) gcObj["hidden"] = true;
        if (gc.pinned) gcObj["pinned"] = true;
        if (gc.bulkHidden) gcObj["bulkHidden"] = true;
        geometricArr.push_back(gcObj);
    }

    json root;
    root["shapes"]        = shapesArr;
    root["intersections"] = intersArr;
    root["coincident"]    = coincidentArr;
    root["geometric"]     = geometricArr;
    return root.dump();
}

bool JsonSerializer::loadShapes(ShapeBox* box, const std::string& data) {
    ShapeRepository::clear(box);
    try {
        json root = json::parse(data);

        const json* shapesArr;
        const json* intersArr = nullptr;
        if (root.is_array()) {
            shapesArr = &root;
        } else {
            shapesArr = &root.at("shapes");
            if (root.contains("intersections")) intersArr = &root.at("intersections");
        }

        // Geçmişten (undo/redo) gelen veri validate()'ten geçmez; segment sınırı
        // burada da uygulanır (bkz. JsonSerializer::kMaxSegments).
        auto segs = [](const json& o) {
            return std::clamp(o.at("segments").get<int>(), kMinSegments, kMaxSegments);
        };

        for (const auto& j : *shapesArr) {
            std::string type = j.at("type");
            // isConstruction (ve Line'da isChamferEdge) toJson()'da yazılıyor ama bu yol
            // Shape::fromJson()'ları KULLANMIYOR (ShapeRepository::create_* ile doğrudan
            // kuruyor) — buradan da okunmazsa bayrak sessizce false'a döner (bkz. daha
            // önce isChamferEdge için bulunan AYNI hata sınıfı). Bu yol undo/redo
            // (HistoryManager::loadShapes) için de KULLANILIYOR.
            if (type == "Point") {
                Point* p = ShapeRepository::create_point(box, j.at("x"), j.at("y"), j.at("r"), j.at("g"), j.at("b"), j.at("s"));
                p->isConstruction = j.value("isConstruction", false);
            } else if (type == "Line") {
                Line* l = ShapeRepository::create_line(box, j.at("x1"), j.at("y1"), j.at("x2"), j.at("y2"), j.at("thickness"), j.at("r"), j.at("g"), j.at("b"));
                l->isChamferEdge = j.value("isChamferEdge", false);
                l->isConstruction = j.value("isConstruction", false);
            } else if (type == "Arc") {
                Arc* a = ShapeRepository::create_arc(box, j.at("cx"), j.at("cy"), j.at("sx"), j.at("sy"), j.at("ex"), j.at("ey"), j.at("thickness"), j.at("r"), j.at("g"), j.at("b"));
                a->isConstruction = j.value("isConstruction", false);
            } else if (type == "Ring") {
                Ring* rg = ShapeRepository::create_ring(box, j.at("x"), j.at("y"), j.at("radius"), j.at("thickness"), segs(j), j.at("r"), j.at("g"), j.at("b"));
                rg->isConstruction = j.value("isConstruction", false);
            } else if (type == "Ellipse") {
                Ellipse* el = ShapeRepository::create_ellipse(box, j.at("cx"), j.at("cy"), j.at("rx"), j.at("ry"), j.at("thickness"), segs(j), j.at("r"), j.at("g"), j.at("b"));
                el->isConstruction = j.value("isConstruction", false);
            }
        }

        std::vector<Shape*> baseShapes(box->shapes);

        if (root.contains("coincident")) {
            for (const auto& entry : root.at("coincident")) {
                if (entry.contains("members")) {
                    CoincidentGroup g;
                    if (entry.contains("pin"))
                        g.pin = stringToMasterCategory(entry.at("pin").get<std::string>());
                    if (entry.contains("hidden"))
                        g.hidden = entry.at("hidden").get<bool>();
                    if (entry.contains("pinned"))
                        g.pinned = entry.at("pinned").get<bool>();
                    if (entry.contains("bulkHidden"))
                        g.bulkHidden = entry.at("bulkHidden").get<bool>();
                    if (entry.contains("rootSide"))
                        g.rootSide = entry.at("rootSide").get<int>();
                    for (const auto& m : entry.at("members")) {
                        int idx = m.at("index").get<int>();
                        ShapeType type = stringToShapeType(m.at("type").get<std::string>());
                        if (idx >= 0 && idx < (int)baseShapes.size())
                            g.members.push_back({baseShapes[idx], type});
                    }
                    if (!g.members.empty())
                        box->coincidentGroups.push_back(g);
                } else if (entry.contains("slaveIndex")) {
                    int idxS = entry.at("slaveIndex").get<int>();
                    ShapeType slaveType = stringToShapeType(entry.at("slaveType").get<std::string>());
                    if (idxS < 0 || idxS >= (int)baseShapes.size()) continue;

                    CoincidentMasterCategory cat = CMC_GRIP;
                    if (entry.contains("masterCategory"))
                        cat = stringToMasterCategory(entry.at("masterCategory").get<std::string>());

                    if (cat == CMC_GRIP && entry.contains("masterIndex")) {
                        int idxM = entry.at("masterIndex").get<int>();
                        if (idxM < 0 || idxM >= (int)baseShapes.size()) continue;
                        ShapeType masterType = stringToShapeType(entry.at("masterType").get<std::string>());
                        CoincidentGroup g;
                        g.members.push_back({baseShapes[idxM], masterType});
                        g.members.push_back({baseShapes[idxS], slaveType});
                        box->coincidentGroups.push_back(g);
                    } else if (cat != CMC_GRIP) {
                        CoincidentGroup g;
                        g.pin = cat;
                        g.members.push_back({baseShapes[idxS], slaveType});
                        box->coincidentGroups.push_back(g);
                    }
                }
            }
        }

        if (root.contains("geometric")) {
            for (const auto& entry : root.at("geometric")) {
                int idx = entry.at("index").get<int>();
                if (idx < 0 || idx >= (int)baseShapes.size()) continue;
                std::string typeStr = entry.at("type").get<std::string>();
                GeometricConstraintType gcType;
                if      (typeStr == "horizontal")      gcType = GC_HORIZONTAL;
                else if (typeStr == "vertical")        gcType = GC_VERTICAL;
                else if (typeStr == "parallel")        gcType = GC_PARALLEL;
                else if (typeStr == "equal_length")    gcType = GC_EQUAL_LENGTH;
                else if (typeStr == "tangent")         gcType = GC_TANGENT;
                else if (typeStr == "length")          gcType = GC_LENGTH;
                else if (typeStr == "radius")          gcType = GC_RADIUS;
                else if (typeStr == "distance_h")      gcType = GC_DISTANCE_H;
                else if (typeStr == "distance_v")      gcType = GC_DISTANCE_V;
                else if (typeStr == "distance_direct") gcType = GC_DISTANCE_DIRECT;
                else if (typeStr == "angle")           gcType = GC_ANGLE;
                else if (typeStr == "point_on_shape")  gcType = GC_POINT_ON_SHAPE;
                else if (typeStr == "equal_radius")    gcType = GC_EQUAL_RADIUS;
                else if (typeStr == "concentric")      gcType = GC_CONCENTRIC;
                else if (typeStr == "fixed_point")     gcType = GC_FIXED_POINT;
                else if (typeStr == "symmetric")       gcType = GC_SYMMETRIC;
                else continue;

                GeometricConstraint gc;
                gc.type = gcType;
                gc.shape = baseShapes[idx];
                if (entry.contains("indexB")) {
                    int idxB = entry.at("indexB").get<int>();
                    if (idxB >= 0 && idxB < (int)baseShapes.size())
                        gc.shapeB = baseShapes[idxB];
                }
                if (entry.contains("gripA"))
                    gc.gripA = stringToShapeType(entry.at("gripA").get<std::string>());
                if (entry.contains("gripB"))
                    gc.gripB = stringToShapeType(entry.at("gripB").get<std::string>());
                if (entry.contains("value"))
                    gc.value = entry.at("value").get<double>();
                if (entry.contains("valueY"))
                    gc.valueY = entry.at("valueY").get<double>();
                if (entry.contains("axisRef"))
                    gc.axisRef = stringToMasterCategory(entry.at("axisRef").get<std::string>());
                if (entry.contains("indexAxis")) {
                    int idxAx = entry.at("indexAxis").get<int>();
                    if (idxAx >= 0 && idxAx < (int)baseShapes.size())
                        gc.axisShape = baseShapes[idxAx];
                }
                if (entry.contains("labelOffset")) {
                    gc.labelOffset = entry.at("labelOffset").get<float>();
                    gc.labelOffsetCustom = true;
                }
                if (entry.contains("sideSign"))
                    gc.sideSign = entry.at("sideSign").get<double>();
                const auto twoBits = [&entry](const char* key) {
                    if (!entry.contains(key)) return -1;
                    const double v = entry.at(key).get<double>();
                    return (v >= 0.0 && v <= 3.0) ? (int)v : -1;
                };
                gc.angleView = twoBits("angleView");
                gc.angleEnds = twoBits("angleEnds");
                if (entry.contains("hidden"))
                    gc.hidden = entry.at("hidden").get<bool>();
                if (entry.contains("pinned"))
                    gc.pinned = entry.at("pinned").get<bool>();
                if (entry.contains("bulkHidden"))
                    gc.bulkHidden = entry.at("bulkHidden").get<bool>();

                box->geometricConstraints.push_back(gc);
            }
        }
        // Eski projelerde ÇAKIŞIKLIĞIN KAPSADIĞI fazlalık nokta-şekil-üzerinde
        // kısıtlamaları bulunabiliyor (bkz. CoincidentConstraint::linkCoincident'teki
        // gerekçe — slot senaryosunda sahne 14 bilinmeyene karşı 19 denkleme çıkıyor ve
        // sonraki MEŞRU kısıtlamalar reddediliyordu). Yükleme sırasında onarılır;
        // yalnızca fazlalık olanlar düşer, geometri DEĞİŞMEZ.
        CoincidentConstraint::dropRedundantPointOnShape(box);

        // Aynı gerekçeyle: TEĞET köşelerde Kırp'ın MUTLAK eşiği (kTrimJoinEps) yüzünden
        // kaynaklanmadan kalmış uçlar burada birleştirilir — kullanıcı bunları ekranda
        // "teğet noktasında İKİ nokta" olarak görüyordu (2026-09-04). Yalnızca kısıtlama
        // eklenir; geometri bu adımda DEĞİŞMEZ (uygulamanın açılış yolundaki
        // `recalculateAll` köşeyi kapatır).
        CoincidentConstraint::weldTangentCorners(box);

        // ── Kesişimler EN SONA bırakıldı ─────────────────────────────────────
        // İKİ sebep:
        //  1. `addIntersection`, bir kesişim noktasını bastırırken `coincidentGroups`a
        //     BAKAR (bir eklemin üzerindeki kesişim işareti gereksizdir ve grip'i
        //     gölgeler — bkz. oradaki 2026-08-29 gerekçesi). Gruplar yüklenmeden
        //     çalıştırılsaydı yüklenen sahne, kaydedilen sahnede OLMAYAN hayalet
        //     noktalar içerirdi.
        //  2. `keepEmptyRecord = true`: kullanıcının Kesişim aracıyla seçtiği ÇİFT,
        //     şekiller o an kesişmiyor olsa bile hatırlanmalı — aksi halde kaydet/
        //     yükle turu kullanıcının seçimini sessizce SİLERDİ
        //     (bkz. IntersectionManager::recalcIntersectionsOf).
        if (intersArr) {
            for (const auto& pair : *intersArr) {
                int idxA = pair.at(0).get<int>();
                int idxB = pair.at(1).get<int>();
                if (idxA >= 0 && idxA < (int)baseShapes.size() &&
                    idxB >= 0 && idxB < (int)baseShapes.size())
                    box->addIntersection(baseShapes[idxA], baseShapes[idxB], true);
            }
        }
        return true;
    } catch (...) {
        return false;
    }
}


// ── Dış veri denetimi ────────────────────────────────────────────────────────
// loadShapes'in OKUDUĞU şemanın aynısı, ama hiçbir şey kurmadan. İki sebeple ayrı:
//  1. loadShapes İLK İŞ olarak sahneyi temizler; bozuk dosyada yarıda kalırsa
//     kullanıcının ekranındaki çizim gitmiş olurdu.
//  2. Sonuç Kotlin'e EŞZAMANLI dönmeli: dosya ancak geçerliyse "mevcut proje"
//     yapılır — aksi halde onPause'daki otomatik kayıt, yanlışlıkla seçilmiş
//     başka bir dosyanın (fotoğraf, belge) ÜZERİNE YAZARDI.
// Şemaya alan eklerken loadShapes ile BİRLİKTE güncelle.
bool JsonSerializer::validate(const std::string& data) {
    try {
        json root = json::parse(data);
        const json& shapes = root.is_array() ? root : root.at("shapes");
        if (!shapes.is_array()) return false;

        auto finite = [](const json& o, const char* key) {
            const json& v = o.at(key);
            // float'a sığmayan double (1e300) dönüşümde tanımsız davranıştır; sığan ama
            // dev bir değer de hesapta taşar → ikisi de reddedilir (bkz. kMaxMagnitude).
            if (!v.is_number() || !(std::fabs(v.get<double>()) <= kMaxMagnitude))
                throw std::runtime_error(key);
        };
        auto optBool = [](const json& o, const char* key) {
            if (o.contains(key) && !o.at(key).is_boolean()) throw std::runtime_error(key);
        };
        auto optString = [](const json& o, const char* key) {
            if (o.contains(key) && !o.at(key).is_string()) throw std::runtime_error(key);
        };
        auto reqString = [](const json& o, const char* key) {
            if (!o.at(key).is_string()) throw std::runtime_error(key);
        };

        // loadShapes'in kurduğu (tanıdığı) şekil sayısı — indekslerin üst sınırı.
        int count = 0;
        for (const auto& j : shapes) {
            if (!j.is_object()) return false;
            reqString(j, "type");
            const std::string type = j.at("type").get<std::string>();
            const char* const* keys = nullptr;
            static const char* const kPoint[]   = {"x","y","r","g","b","s",nullptr};
            static const char* const kLine[]    = {"x1","y1","x2","y2","thickness","r","g","b",nullptr};
            static const char* const kArc[]     = {"cx","cy","sx","sy","ex","ey","thickness","r","g","b",nullptr};
            static const char* const kRing[]    = {"x","y","radius","thickness","r","g","b",nullptr};
            static const char* const kEllipse[] = {"cx","cy","rx","ry","thickness","r","g","b",nullptr};
            if      (type == "Point")   keys = kPoint;
            else if (type == "Line")    keys = kLine;
            else if (type == "Arc")     keys = kArc;
            else if (type == "Ring")    keys = kRing;
            else if (type == "Ellipse") keys = kEllipse;
            else continue;   // tanınmayan tip: loadShapes de atlıyor, indeks tüketmez

            for (const char* const* k = keys; *k; ++k) finite(j, *k);
            if (type == "Ring" || type == "Ellipse") {
                const json& s = j.at("segments");
                if (!s.is_number_integer()) return false;
                long long n = s.get<long long>();
                if (n < kMinSegments || n > kMaxSegments) return false;
            }
            optBool(j, "isConstruction");
            optBool(j, "isChamferEdge");
            ++count;
        }

        auto index = [count](const json& o, const char* key) {
            const json& v = o.at(key);
            if (!v.is_number_integer()) throw std::runtime_error(key);
            long long i = v.get<long long>();
            if (i < 0 || i >= count) throw std::out_of_range(key);
        };

        if (root.is_object() && root.contains("coincident")) {
            const json& arr = root.at("coincident");
            if (!arr.is_array()) return false;
            for (const auto& e : arr) {
                if (!e.is_object()) return false;
                if (e.contains("members")) {
                    const json& members = e.at("members");
                    if (!members.is_array()) return false;
                    for (const auto& m : members) {
                        if (!m.is_object()) return false;
                        index(m, "index");
                        reqString(m, "type");
                    }
                    optString(e, "pin");
                    optBool(e, "hidden");
                } else if (e.contains("slaveIndex")) {
                    index(e, "slaveIndex");
                    reqString(e, "slaveType");
                    optString(e, "masterCategory");
                    if (e.contains("masterIndex")) {
                        index(e, "masterIndex");
                        reqString(e, "masterType");
                    }
                }
            }
        }

        if (root.is_object() && root.contains("geometric")) {
            const json& arr = root.at("geometric");
            if (!arr.is_array()) return false;
            for (const auto& e : arr) {
                if (!e.is_object()) return false;
                index(e, "index");
                reqString(e, "type");
                if (e.contains("indexB"))    index(e, "indexB");
                if (e.contains("indexAxis")) index(e, "indexAxis");
                for (const char* k : {"gripA", "gripB", "axisRef"}) optString(e, k);
                for (const char* k : {"value", "valueY", "labelOffset", "sideSign", "angleView", "angleEnds"})
                    if (e.contains(k)) finite(e, k);
                optBool(e, "hidden");
            }
        }

        if (root.is_object() && root.contains("intersections")) {
            const json& arr = root.at("intersections");
            if (!arr.is_array()) return false;
            for (const auto& pair : arr) {
                if (!pair.is_array() || pair.size() < 2) return false;
                for (int k = 0; k < 2; ++k) {
                    const json& v = pair.at(k);
                    if (!v.is_number_integer()) return false;
                    long long i = v.get<long long>();
                    if (i < 0 || i >= count) return false;
                }
            }
        }
        return true;
    } catch (...) {
        return false;
    }
}
