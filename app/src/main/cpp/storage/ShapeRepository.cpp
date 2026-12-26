#include "ShapeRepository.h"
#include "../ShapeBox.h"
#include "../primitives/Point.h"
#include "../editing/CornerArtifacts.h"
#include "../editing/IntersectionManager.h"
#include "../constraints/solver/ConstraintSolver.h"
#include "../utils/DisplayFormat.h"
#include <algorithm>
#include <cmath>
#include <vector>
#include <set>
#include <sstream>
#include <iomanip>
#include "../utils/Lang.h"

Point* ShapeRepository::create_point(ShapeBox* box, double x, double y, float r, float g, float b, float s) {
    auto p = new Point(x, y, r, g, b, s);
    box->shapes.push_back(p);
    box->points.push_back(p->body);
    box->size++;
    return p;
}

Line* ShapeRepository::create_line(ShapeBox* box, double x1, double y1, double x2, double y2,
                                   float thickness, float r, float g, float b) {
    auto p = new Line(x1, y1, x2, y2, thickness, r, g, b);
    box->shapes.push_back(p);
    box->bodies.push_back(p->body);
    box->points.push_back(p->startPoint);
    box->points.push_back(p->endPoint);
    box->size++;
    return p;
}

Arc* ShapeRepository::create_arc(ShapeBox* box, double cx, double cy, double sx, double sy, double ex, double ey,
                                 float thickness, float r, float g, float b) {
    auto p = new Arc(cx, cy, sx, sy, ex, ey, thickness, r, g, b);
    box->shapes.push_back(p);
    box->bodies.push_back(p->body);
    box->points.push_back(p->centerPoint);
    if (!p->body->is_fullCircle()) {
        box->points.push_back(p->startPoint);
        box->points.push_back(p->endPoint);
    }
    box->size++;
    return p;
}

Ring* ShapeRepository::create_ring(ShapeBox* box, double x, double y, double radius, float thickness,
                                   int segments, float r, float g, float b) {
    auto p = new Ring(x, y, radius, thickness, segments, r, g, b);
    box->shapes.push_back(p);
    box->bodies.push_back(p->body);
    box->points.push_back(p->centerPoint);
    box->size++;
    return p;
}

void ShapeRepository::create_rect(ShapeBox* box, double x1, double y1, double x2, double y2,
                                  float thickness, float r, float g, float b) {
    double left = std::min(x1, x2), right = std::max(x1, x2);
    double bottom = std::min(y1, y2), top = std::max(y1, y2);

    Line* topLine    = create_line(box, left, top, right, top, thickness, r, g, b);
    Line* rightLine  = create_line(box, right, top, right, bottom, thickness, r, g, b);
    Line* bottomLine = create_line(box, right, bottom, left, bottom, thickness, r, g, b);
    Line* leftLine   = create_line(box, left, bottom, left, top, thickness, r, g, b);

    box->linkCoincident(topLine, END_POINT, rightLine, START_POINT);
    box->linkCoincident(rightLine, END_POINT, bottomLine, START_POINT);
    box->linkCoincident(bottomLine, END_POINT, leftLine, START_POINT);
    box->linkCoincident(leftLine, END_POINT, topLine, START_POINT);

    box->addHorizontal(topLine);
    box->addHorizontal(bottomLine);
    box->addVertical(rightLine);
    box->addVertical(leftLine);
}

bool ShapeRepository::create_polygon(ShapeBox* box, double cx, double cy, double radius, int sides,
                                     float thickness, float r, float g, float b) {
    if (sides < 3) {
        box->reportConstraintConflict(TR("Çokgen en az 3 kenara sahip olmalı.", "A polygon must have at least 3 sides."));
        return false;
    }
    if (radius < 1.0f) {
        box->reportConstraintConflict(TR("Çokgen yarıçapı çok küçük.", "Polygon radius is too small."));
        return false;
    }

    std::vector<double> vx(sides), vy(sides);
    for (int i = 0; i < sides; i++) {
        double angle = i * 2.0 * M_PI / sides;
        vx[i] = cx + radius * std::cos(angle);
        vy[i] = cy + radius * std::sin(angle);
    }

    std::vector<Line*> edges(sides);
    for (int i = 0; i < sides; i++) {
        int j = (i + 1) % sides;
        edges[i] = create_line(box, vx[i], vy[i], vx[j], vy[j], thickness, r, g, b);
    }
    for (int i = 0; i < sides; i++) {
        int j = (i + 1) % sides;
        box->linkCoincident(edges[i], END_POINT, edges[j], START_POINT);
    }

    // Çevrel daire — yardımcı (construction) geometri, mavi gösterilir (kullanıcı
    // isteği 2026-08-25, FreeCAD'deki gibi). `isConstruction` yalnızca RENDER'ı
    // etkiler, çözücüyü değil.
    Ring* circle = create_ring(box, cx, cy, radius, thickness, 64, r, g, b);
    circle->isConstruction = true;

    // ── ÇOKGEN ARTIK KISITLI BİR BÜTÜN (2026-08-30 kullanıcı isteği) ──────────
    // KARAR DEĞİŞTİ: daire eskiden bilinçli olarak kenarlara BAĞLANMIYORDU
    // ("akıllı olmayan construction circle"). Kullanıcı üç şey istedi ve üçü de
    // aynı iki kısıtlama ailesinden geliyor:
    //   1. "taşırken dairesiyle birlikte asıl şekil de taşınsın"
    //   2. "kenar uzunluklarının eşitliği taşırken bozulmasın"
    //   3. "bir kenara uzunluk verince tüm kenarlar aynı uzunluğu alsın"
    // Ölçülen eski davranış: daire 116 birim gidip şekli geride bırakıyor, bir köşe
    // sürüklenince kenar yayılımı 26.8 oluyor, bir kenara uzunluk verince yalnızca
    // o kenar değişiyordu.
    //
    // (a) KÖŞELER DAİRENİN ÜZERİNDE — her köşe için bir PointOnShape. Daire ile
    //     çokgen tek bir kısıtlama grafına girer: hangisi taşınırsa öteki gelir.
    // (b) KENARLAR EŞİT — ZİNCİR halinde (0=1, 1=2, ... n-2=n-1), n-1 kısıtlama.
    //     Her çifti bağlamak (n(n-1)/2) aynı şeyi söyler ama sistemi gereksiz
    //     büyütür; zincir eşitliği zaten geçişli olarak yayar.
    //
    // Serbestlik sayımı (n kenar): DOF 4n+3 (kenarlar + daire), kısıtlama
    // 2n (uç uca çakışıklık) + n (PointOnShape) + (n-1) = 4n-1 → geriye 4 kalır:
    // cx, cy, yarıçap ve DÖNME. Düzgün bir çokgenin gerçek serbestliği tam budur —
    // sistem aşırı-kısıtlı DEĞİL.
    //
    // Hepsi `solveNow=false` ile kurulur: kısıtlamalar yerleşmeden çözmek yarım bir
    // sistemi çözerdi. Geometri zaten tam sağlanmış durumda yaratıldığı için sonda
    // tek bir çözüm yeterli (ve çelişki çıkmaz).
    for (int i = 0; i < sides; i++)
        box->addPointOnShape(edges[i], START_POINT, circle, /*solveNow=*/false);
    for (int i = 0; i + 1 < sides; i++)
        box->addEqualLength(edges[i], edges[i + 1], /*solveNow=*/false);

    box->enforceConstraints(circle, CENTER_POINT_RING);
    return true;
}

Ellipse* ShapeRepository::create_ellipse(ShapeBox* box, double cx, double cy, double rx, double ry,
                                         float thickness, int segments, float r, float g, float b) {
    auto p = new Ellipse(cx, cy, rx, ry, thickness, segments, r, g, b);
    box->shapes.push_back(p);
    box->bodies.push_back(p->body);
    box->points.push_back(p->centerPoint);
    box->points.push_back(p->rxPoint);
    box->points.push_back(p->ryPoint);
    box->size++;
    return p;
}

void ShapeRepository::reloadGPU(ShapeBox* box) {
    for (auto point : box->points) point->setupGPU();
    for (auto body : box->bodies) body->setupGPU();
}

// Dokunulan noktada BİRDEN FAZLA şekil aday olabilir. Eskiden kural yalnızca
// "şekiller listesini TERS tara, İLK isabet kazanır" (yani en son çizilen) idi ve
// hiçbir ÖNCELİK yoktu. Bunun iki somut bedeli ölçüldü (2026-08-29):
//   1. Kullanıcının çizmediği, TÜRETİLMİŞ bir kesişim noktası (`intersectionRecords`)
//      listenin sonunda olduğu için bir çizginin GRIP'ini gölgeliyordu: kullanıcı eklemi
//      tuttuğunu sanıp hiçbir kısıtlaması olmayan o noktayı sürüklüyordu.
//   2. Daha YENİ bir şeklin GÖVDESİ, daha ESKİ bir şeklin GRIP'ini yenebiliyordu —
//      oysa grip küçük ve nişan alınmış bir hedeftir, gövde ise geniş.
// (Şeklin KENDİ İÇİNDE grip'ler zaten gövdeden önce geliyordu — bkz. Line::hitTest;
// eksik olan ŞEKİLLER ARASI öncelikti.)
//
// Sıra: (0) kullanıcı şekillerinin GRIP'leri ve kullanıcının çizdiği Nokta'lar,
//       (1) kullanıcı şekillerinin GÖVDELERİ,
//       (2) TÜRETİLMİŞ kesişim noktaları — en son, çünkü düzenlenebilir değiller.
// Aynı öncelik içinde eski kural korunur: en son çizilen kazanır.
// TÜRETİLMİŞ nokta: kullanıcının çizmediği, kesişim/teğetlik sonucu üretilmiş Point.
bool ShapeRepository::isDerivedIntersectionPoint(const ShapeBox* box, Shape* shape) {
    if (!box || !shape) return false;
    for (const auto& rec : box->intersectionRecords)
        for (Point* p : rec.resultPoints)
            if ((Shape*)p == shape) return true;
    return false;
}

bool ShapeRepository::hasAnyConstraintReferencing(const ShapeBox* box, Shape* shape) {
    if (!box || !shape) return false;
    for (const auto& g : box->coincidentGroups)
        for (const auto& m : g.members)
            if (m.first == shape) return true;
    for (const auto& gc : box->geometricConstraints)
        if (gc.shape == shape || gc.shapeB == shape) return true;
    return false;
}

bool ShapeRepository::promoteDerivedPoint(ShapeBox* box, Shape* shape) {
    if (!box || !shape) return false;
    auto* pt = dynamic_cast<Point*>(shape);
    if (!pt) return false;

    bool found = false;
    std::vector<Shape*> hosts;   // noktayı doğuran şekiller (kayıt silinmeden yakalanır)
    auto it = box->intersectionRecords.begin();
    while (it != box->intersectionRecords.end()) {
        auto& pts = it->resultPoints;
        auto pit = std::find(pts.begin(), pts.end(), pt);
        if (pit != pts.end()) {
            pts.erase(pit);
            found = true;
            // Noktanın DOĞDUĞU iki şekil — terfiden sonra ona bağlanacaklar (aşağıya bak).
            hosts.push_back(it->shapeA);
            hosts.push_back(it->shapeB);
        }
        // Kaydın SON noktası da terfi ettiyse kaydın kendisi anlamsızdır. Kaydı
        // bırakmak zararsız görünür ama `removeIntersectionsOf` shapeA/shapeB
        // eşleşmesiyle çalışır; boş kayıtların birikmesine gerek yok.
        if (it->resultPoints.empty()) it = box->intersectionRecords.erase(it);
        else ++it;
    }
    if (!found) return false;

    // Artık kullanıcının noktası: türetilmiş kırmızısından normal nokta rengine
    // döner — 2026-08-30'da kullanıcının istediği "türetilmiş noktalar görsel
    // olarak da ayrılsın" farkının diğer yarısı.
    applyUserPointColor(box, pt);

    // ── ANLAMIN KORUNMASI ────────────────────────────────────────────────────
    // Nokta kaydından çıktı, ama o noktanın NE OLDUĞU kayıtta yazıyordu: "şu iki
    // şeklin kesişimi". Bağ kurulmazsa terfi o anlamı SİLER.
    //
    // Kullanıcı bunu ilk denemede yakaladı (2026-08-30, cihaz): iki çizginin
    // kesişim noktasını ORİJİNE çakışık yaptı; nokta orijine gitti ama çizgiler
    // YERİNDE kaldı — gerçek kesişim 72 birim ötede. Çünkü terfiden sonra nokta
    // ile çizgiler arasında hiçbir kısıtlama YOKTU (ölçüm: `geom=0`).
    //
    // Çare kesişim noktasının kendi TANIMI: "her iki şeklin ÜZERİNDE olan nokta"
    // = her iki şekle bir PointOnShape. Böylece nokta nereye bağlanırsa çizgiler
    // onu takip eder, nokta da çizgilerden ayrılamaz.
    //
    // `solveNow=false`: bağların hepsi kurulmadan çözmek yarım bir sistemi çözerdi.
    // Tek çözüm en sonda, hepsi yerindeyken yapılır.
    //
    // Yeniden-girme (recursion) YOK: `ShapeBox::addPointOnShape` cephesi geri
    // dönüp `promoteDerivedPoint` çağırır, ama nokta artık hiçbir kayıtta
    // olmadığı için orada `found` false çıkar ve zincir hemen durur.
    bool linked = false;
    for (Shape* host : hosts) {
        if (!host || host == (Shape*)pt) continue;
        if (box->addPointOnShape((Shape*)pt, BODY_POINT, host, /*solveNow=*/false))
            linked = true;
    }
    if (linked) box->enforceConstraints((Shape*)pt, BODY_POINT);
    return true;
}

void ShapeRepository::applyUserPointColor(ShapeBox* box, Point* pt) {
    if (!pt) return;
    // Artık türetilmiş değil: halka yerine dolu daire olarak çizilsin
    // (bkz. Shape::isDerivedPoint, fragment.glsl uIsDerivedPoint).
    pt->isDerivedPoint = false;
    // PointDrawTool::drawPreview'daki kullanıcı noktası rengiyle AYNI.
    pt->r = 0.7f; pt->g = 0.7f; pt->b = 0.7f;
    if (pt->body) pt->body->setColorNoGPU(0.7f, 0.7f, 0.7f);
    // Renk VBO'da durur (bkz. Basic_Point::updatePosition'ın yazdığı 6 float), ama
    // buraya dokunma thread'inden gelinir — GL çağrısı YAPILAMAZ. GL thread'i
    // tazelesin diye bayrak bırakılır.
    if (box) box->gpuDataDirty = true;
}

static int hitPriorityRank(ShapeType part, bool derived) {
    // Türetilmiş noktalar GÖVDELERİN ÜSTÜNDE, grip'lerin ALTINDA.
    //
    // ÜSTÜNDE, çünkü kullanıcının onlara İHTİYACI VAR (2026-08-29 bildirimi): "teğet ve
    // kesişim gibi durumlarda yaratılan o yeni noktaya ihtiyacım olacak — konumunu
    // görmek istediğimde ya da tam teğet noktasına başka bir noktayı çakışık yapmak
    // istediğimde." Gerçek bir kesişmede o noktanın üzerinde İKİ GÖVDE vardır; gövdelerin
    // altına konursa nokta pratikte SEÇİLEMEZ hale gelirdi (ilk denemede öyle olmuştu).
    // Kullanıcı zaten oraya NİŞAN ALIYOR — grip gibi küçük ve kesin bir hedef.
    //
    // ALTINDA, çünkü asıl hata buydu: türetilmiş bir nokta bir çizginin GRIP'inin
    // üzerine düştüğünde onu gölgeliyordu (kullanıcı eklemi tuttuğunu sanıp kısıtlamasız
    // noktayı sürüklüyordu). Grip her zaman önce gelir.
    //
    // Ayrıca türetilmiş noktalar SEÇİLEBİLİR ama SÜRÜKLENEMEZ (bkz. InputHandler):
    // konumları hesaplanmış bir SONUÇtur, kullanıcının taşıyabileceği bir girdi değil.
    switch (part) {
        case ShapeType::BODY_LINE: case ShapeType::BODY_ARC:
        case ShapeType::BODY_RING: case ShapeType::BODY_ELLIPSE:
            return 2;
        default:
            return derived ? 1 : 0;   // grip'ler / kullanıcı Nokta'sı = 0
    }
}

// Dokunulan noktanın, isabet eden PARÇAYA olan gerçek uzaklığı. Grip'lerde grip'in
// konumuna, gövdelerde geometrinin kendisine bakılır. Eşit öncelikli adaylar arasında
// KARAR VERİCİ budur (bkz. findShapeAt).
static double hitDistance(ShapeBox* box, const SelectionResult& c, double wx, double wy) {
    if (!box || !c.bShape || !c.bShape->parent) return 1e18;
    Shape* parent = c.bShape->parent;
    ShapeType t = c.part;
    if (t != ShapeType::BODY_LINE && t != ShapeType::BODY_ARC &&
        t != ShapeType::BODY_RING && t != ShapeType::BODY_ELLIPSE) {
        double gx, gy;
        if (box->getGripPosition(parent, t, gx, gy)) return std::hypot(wx - gx, wy - gy);
        return 1e18;
    }
    IntersectionData d = parent->getIntersectionData();
    switch (d.category) {
        case CAT_LINE: {
            const double ax = d.line.x1, ay = d.line.y1;
            const double vx = d.line.x2 - ax, vy = d.line.y2 - ay;
            const double ll = vx * vx + vy * vy;
            double u = ll > 1e-12 ? ((wx - ax) * vx + (wy - ay) * vy) / ll : 0.0;
            u = u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
            return std::hypot(wx - (ax + u * vx), wy - (ay + u * vy));
        }
        case CAT_ARC:
            return std::fabs(std::hypot(wx - d.arc.cx, wy - d.arc.cy) - d.arc.radius);
        case CAT_POINT:
            return std::hypot(wx - d.point.x, wy - d.point.y);
        default:
            return 1e18;
    }
}

SelectionResult ShapeRepository::shapeAt(ShapeBox* box, float worldX, float worldY, float tolerance) {
    SelectionResult best;
    if (!box) return best;

    std::set<Shape*> derived;
    for (const auto& rec : box->intersectionRecords)
        for (Point* p : rec.resultPoints) derived.insert((Shape*)p);

    // ÖNCELİK (grip > türetilmiş nokta > gövde) BİRİNCİ ölçüt, MESAFE ikinci ölçüt.
    //
    // Eskiden mesafe HİÇ bakılmıyordu: aynı öncelikteki adaylar arasında listede
    // en SONDAKİ (ters tarandığı için en YENİ çizilen) şekil kazanıyordu. Kullanıcı
    // bunu 2026-09-02'de bildirdi: *"iyice yaklaştırdığımda ekrana tıkladığım nokta
    // tam olarak seçmek istediğim şeklin üzerinde olmuyor."* Aynı kusur grip-öncelikli
    // modlarda 2026-09-01'de düzeltilmişti (bkz. ModeDispatcher::
    // findNearestGripSkippingBodies) ama SELECT modunun kullandığı BU fonksiyona
    // hiç uygulanmamıştı.
    //
    // AYNI NOKTADAKİ GRIP'LER (kullanıcı kararı 2026-11-16): birbirine toleransın %2'sinden yakın iki grip
    // arasında X/Y EKSENİNE ÇİVİLİ olan kazanır (mesafeden bağımsız). Emülatörde görüldü: tam açık makasta
    // kayan ayak (X eksenine çivili) ile kol ucu B (platform üzerinde) (50, 0)'da üst üste; dokunma B'yi
    // seçiyordu — B |B| = 50 çemberine bağlı, içeri çekilemiyor, makas "takılmış" görünüyordu. Orijine
    // çivili grip DAHİL DEĞİL: hiç hareket edemez, öne almak sürüklemeyi tamamen engellerdi.
    auto axisPinned = [&](const SelectionResult& c) {
        if (!c.bShape || !c.bShape->parent) return false;
        const CoincidentMasterCategory k = box->gripPinCategory(c.bShape->parent, c.part);
        return k == CMC_AXIS_X || k == CMC_AXIS_Y;
    };
    // İKİNCİ KURAL (kullanıcı onayı 2026-11-17): eksen pini eşitse "nokta şekil üzerinde" ile BAĞLI OLMAYAN uç kazanır.
    // Çokgen aracında her köşede bir kenarın BAŞI (çevrel dairede) ile önceki kenarın SONU (yalnız çakışık) üst üste;
    // eşit uzaklıkta ters taramada ilk görülen kazandığından yalnız köşe 0'da SON seçiliyordu — o köşe dışa çekilince
    // çokgen büyüyor, öbür köşelerde BAŞ seçiliyor ve snapDraggedGripToPointOnShape onu eski daireye yapıştırdığı için
    // köşe kıpırdamıyordu (ölçüldü: 3/4/6-gen, yalnız köşe 0'da R 20 → 25; kullanıcı beşgende doğruladı).
    auto posBound = [&](const SelectionResult& c) {
        if (!c.bShape || !c.bShape->parent) return false;
        for (const auto& gc : box->geometricConstraints)
            if (gc.type == GC_POINT_ON_SHAPE && gc.shape == c.bShape->parent && gc.gripA == c.part) return true;
        return false;
    };
    int bestRank = 3;
    double bestDist = 1e18;
    double bestGx = 0, bestGy = 0; bool bestGrip = false, bestPinned = false, bestBound = false;
    for (auto it = box->shapes.rbegin(); it != box->shapes.rend(); ++it) {
        SelectionResult c = (*it)->hitTest(worldX, worldY, tolerance);
        if (c.part == ShapeType::NONE) continue;
        int rank = hitPriorityRank(c.part, derived.count(*it) > 0);
        if (rank > bestRank) continue;
        double dist = hitDistance(box, c, worldX, worldY);
        double gx = 0, gy = 0;
        const bool grip = rank == 0 && c.bShape && c.bShape->parent && box->getGripPosition(c.bShape->parent, c.part, gx, gy);
        const bool pinned = grip && axisPinned(c);
        const bool bound = grip && posBound(c);
        bool take = rank < bestRank || dist < bestDist;
        if (rank == bestRank && grip && bestGrip && std::hypot(gx - bestGx, gy - bestGy) < 0.02 * tolerance) {
            if (pinned != bestPinned) take = pinned;       // aynı noktadaki grip'ler: eksene çivili olan
            else if (bound != bestBound) take = !bound;    // sonra: şekle bağlı OLMAYAN
        }
        if (take) { bestRank = rank; bestDist = dist; best = c; bestGx = gx; bestGy = gy; bestGrip = grip; bestPinned = pinned; bestBound = bound; }
    }

    return best;
}

SelectionResult ShapeRepository::findShapeAt(ShapeBox* box, float worldX, float worldY, float tolerance) {
    const SelectionResult best = shapeAt(box, worldX, worldY, tolerance);
    // Seçimi değiştiren TEK YER burasıdır. `Basic_*::hitTest` eskiden isabet edince
    // `isSelected`'ı KENDİSİ toggle ediyordu — yani bir SORGU sessizce durum
    // değiştiriyordu. Bunun bedeli ölçüldü (2026-08-29): sürüklenen şekil seçili
    // kaldığı için seçim dokunuştan dokunuşa birikiyor ve ikinci sürükleme kazara
    // ÇOKLU-TAŞIMAYA sapıp kısıtlamaları hiç çözmeden eskizi bozuyordu. Ayrıca her
    // moddaki hit-test döngüsü, TİP FİLTRESİNE takılıp REDDETTİĞİ şekilleri bile
    // toggle'lıyordu. Artık hitTest saf; toggle yalnızca burada, yalnızca KAZANANA.
    //
    // Toggle (set değil) korunuyor: SELECT modunda seçili bir şekle tekrar dokunmak
    // onu seçimden ÇIKARIR — kullanıcının çoklu seçim jesti budur.
    if (best.bShape) best.bShape->isSelected = !best.bShape->isSelected;
    return best;
}

// BÜTÜN ŞEKLE uygulanan kısıtlamalar için (Yatay/Dikey/Paralel/Eş Uzunluk/Teğet/Eş
// Yarıçap/Eş Merkezli): parmağa GÖVDESİ en yakın şekil kazanır, grip önceliği YOKTUR.
//
// NEDEN (2026-11-04, DIN rayı kesiti emülatörde çizilirken ölçüldü): findShapeAt'in
// "grip > gövde" önceliği SELECT için doğru (eklemi tutmak gövdeyi tutmaktan önce
// gelir), ama Yatay/Dikey çizginin TAMAMINA uygulanır. 4 birimlik bir flanş ucunun
// (kenar 11) TAM ÜSTÜNE dokunmak, 2 birim ötedeki köşe grip'i tolerans (5/zoom)
// içinde kaldığı için o köşenin ÖTEKİ çizgisini (kenar 0) seçiyordu; Dikey, kenar 0'ın
// Yatay'ının yerine geçip flanşı 90° çevirdi. Kısa kenarlı profillerde (sac, ray,
// köşebent) bu her köşede olur.
// Seçim vurgusu findShapeAt'teki gibi YALNIZCA kazanan için toggle edilir.
// En yakın gövde seçiminde YARDIMCI geometri, tolerans içinde NORMAL bir aday varsa
// KAYBEDER (uzaklıktan bağımsız); ikisi de aynı türdeyse yakın olan kazanır.
//
// EMÜLATÖRDE GÖRÜLDÜ (2026-11-05, 19" rack paneli): Dizi deliklerin merkezlerinden
// geçen yardımcı omurgalar kuruyor. Ø6.5 deliğin MERKEZİNE dokunup Aynala verince
// omurga (uzaklık 0) delikten (uzaklık r = 3.25) yakın sayılıp aynalandı. Yardımcı
// geometri iskelettir; kullanıcının dokunduğu şey neredeyse her zaman üstündeki parça.
bool ShapeRepository::nearerBody(bool candConstruction, double candDist,
                                 bool bestConstruction, double bestDist) {
    if (candConstruction != bestConstruction) return !candConstruction;
    // ÜST ÜSTE GÖVDELER (2026-11-29, metamorfik tohum 5): aynı yerde duran iki ayrı çizgi (dikdörtgen kenarı + kopyası)
    // dokunuşa 0.6113102867 / 0.6113102892 uzakta — seçim yuvarlamaya kalıyor, 180° sahnede öbürü seçiliyordu. Fark
    // kKeepTopBodyEps'ten küçükse yer değiştirmez: çağıranlar üstten aşağı taradığı için ÜSTTEKİ (en son çizilen) kalır.
    constexpr double kKeepTopBodyEps = 1e-6;
    return candDist < bestDist - kKeepTopBodyEps;
}

SelectionResult ShapeRepository::nearestGripOf(ShapeBox* box, Shape* shape, float worldX, float worldY, float tolerance) {
    SelectionResult best;
    if (!box || !shape) return best;
    std::vector<BasicShape*> points, bodies;
    shape->getSubShapes(points, bodies);
    float bestDistSq = 0.0f;
    for (BasicShape* p : points) {
        if (!p || p->hitTest(worldX, worldY, tolerance).part == NONE) continue;
        double gx, gy;
        if (!box->getGripPosition(shape, p->shape_type, gx, gy)) continue;
        const float dsq = (gx - worldX) * (gx - worldX) + (gy - worldY) * (gy - worldY);
        if (best.bShape == nullptr || dsq < bestDistSq) {
            best.bShape = p;
            best.part = p->shape_type;
            bestDistSq = dsq;
        }
    }
    return best;
}

std::vector<SelectionResult> ShapeRepository::gripsAtSamePoint(ShapeBox* box, Shape* anchorShape, ShapeType anchorPart, float tolerance) {
    std::vector<SelectionResult> out;
    double ax, ay;
    if (!box || !anchorShape || !box->getGripPosition(anchorShape, anchorPart, ax, ay)) return out;
    const double tol = 0.02 * tolerance;
    bool haveAnchor = false;
    for (auto it = box->shapes.rbegin(); it != box->shapes.rend(); ++it) {
        Shape* sh = *it;
        if (!sh->isVisible()) continue;
        std::vector<BasicShape*> points, bodies;
        sh->getSubShapes(points, bodies);
        for (BasicShape* p : points) {
            if (!p) continue;
            double gx, gy;
            if (!box->getGripPosition(sh, p->shape_type, gx, gy)) continue;
            if (std::hypot(gx - ax, gy - ay) > tol) continue;
            SelectionResult r; r.bShape = p; r.part = p->shape_type;
            out.push_back(r);
            if (sh == anchorShape && p->shape_type == anchorPart) haveAnchor = true;
        }
    }
    if (!haveAnchor) out.clear();
    return out;
}

int ShapeRepository::applySnapConstraints(ShapeBox* box, size_t firstNew, const std::vector<SnapTarget>& targets, bool ortho) {
    if (!box || firstNew >= box->shapes.size()) return 0;
    const std::vector<Shape*> created(box->shapes.begin() + (long)firstNew, box->shapes.end());
    auto same = [](double ax, double ay, double bx, double by) {
        return std::hypot(ax - bx, ay - by) <= 1e-9 * std::max(1.0, std::fabs(ax) + std::fabs(ay));
    };
    auto isCreated = [&](Shape* s) { return std::find(created.begin(), created.end(), s) != created.end(); };
    int added = 0;
    for (const auto& t : targets) {
        double tx = t.x, ty = t.y;
        if (t.kind == SnapTarget::GRIP) {
            tx = 0.0; ty = 0.0;
            if (t.shape && !box->getGripPosition(t.shape, t.part, tx, ty)) continue;
        }
        if (t.shape && isCreated(t.shape)) continue;
        for (Shape* ns : created) {
            std::vector<BasicShape*> pts, bodies;
            ns->getSubShapes(pts, bodies);
            for (BasicShape* p : pts) {
                if (!p) continue;
                const ShapeType part = p->shape_type;
                double gx, gy;
                if (!box->getGripPosition(ns, part, gx, gy) || !same(gx, gy, tx, ty)) continue;
                switch (t.kind) {
                    case SnapTarget::GRIP:
                        if (!t.shape) {
                            if (box->gripPinCategory(ns, part) == CMC_ORIGIN) break;
                            if (box->addCoincidentToAxis(CMC_ORIGIN, ns, part)) ++added;
                        } else {
                            const int g = box->findGroupFor(ns, part);
                            if (g >= 0 && g == box->findGroupFor(t.shape, t.part)) break;
                            if (box->addCoincident(ns, part, t.shape, t.part)) ++added;
                        }
                        break;
                    case SnapTarget::AXIS: {
                        const CoincidentMasterCategory k = box->gripPinCategory(ns, part);
                        if (k == t.axis || k == CMC_ORIGIN) break;
                        if (box->addCoincidentToAxis(t.axis, ns, part)) ++added;
                        break;
                    }
                    case SnapTarget::BODY:
                        if (box->addPointOnShape(ns, part, t.shape)) ++added;
                        break;
                    case SnapTarget::TANGENT:
                        if (!dynamic_cast<Line*>(ns)) break;
                        if (!box->hasGeometricConstraintPair(ns, t.shape, GC_TANGENT) && box->addTangent(ns, t.shape)) ++added;
                        if (box->addPointOnShape(ns, part, t.shape)) ++added;
                        break;
                }
            }
        }
    }
    if (ortho) {
        for (Shape* ns : created) {
            auto* l = dynamic_cast<Line*>(ns);
            if (!l) continue;
            const double L = std::hypot(l->x2 - l->x1, l->y2 - l->y1);
            if (L < 1e-9) continue;
            const double tol = 1e-12 * std::max(1.0, std::fabs(l->x1) + std::fabs(l->y1) + L);
            if (std::fabs(l->y2 - l->y1) <= tol && !box->hasGeometricConstraint(l, GC_HORIZONTAL)) { if (box->addHorizontal(l)) ++added; }
            else if (std::fabs(l->x2 - l->x1) <= tol && !box->hasGeometricConstraint(l, GC_VERTICAL)) { if (box->addVertical(l)) ++added; }
        }
    }
    return added;
}

double ShapeRepository::bodyDistance(ShapeBox* box, Shape* shape, float worldX, float worldY) {
    if (!box || !shape) return 1e18;
    IntersectionData d = shape->getIntersectionData();
    switch (d.category) {
        case CAT_LINE: {
            const double ax = d.line.x1, ay = d.line.y1;
            const double vx = d.line.x2 - ax, vy = d.line.y2 - ay;
            const double ll = vx * vx + vy * vy;
            double u = ll > 1e-12 ? ((worldX - ax) * vx + (worldY - ay) * vy) / ll : 0.0;
            u = u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
            return std::hypot(worldX - (ax + u * vx), worldY - (ay + u * vy));
        }
        case CAT_ARC:
            return std::fabs(std::hypot(worldX - d.arc.cx, worldY - d.arc.cy) - d.arc.radius);
        // EMÜLATÖRDE GÖRÜLDÜ (2026-11-05, 19" rack paneli): bu iki durum EKSİKTİ, daire
        // ve elips `default`a düşüp 1e18 alıyordu → tolerans içindeki HERHANGİ bir çizgi
        // her zaman kazanıyordu. Panel kenarından 6 birim yukarıdaki Ø6.5 deliğin TAM
        // ortasına dokunulup Dizi verilince deliğin değil panel KENARININ 6 kopyası çıktı.
        case CAT_RING:
            return std::fabs(std::hypot(worldX - d.ring.cx, worldY - d.ring.cy) - d.ring.radius);
        case CAT_ELLIPSE: {
            // Elipse en yakın noktanın kapalı formu yok: kaba örnekleme + en iyi örneğin
            // komşuluğunda daraltma. Yalnızca SIRALAMA için (hangi gövde parmağa en
            // yakın), mikron hassasiyeti gerekmiyor.
            const double cx = d.ellipse.cx, cy = d.ellipse.cy;
            const double rx = d.ellipse.rx, ry = d.ellipse.ry;
            auto distAt = [&](double t) {
                return std::hypot(worldX - (cx + rx * std::cos(t)), worldY - (cy + ry * std::sin(t)));
            };
            constexpr int kSamples = 128;
            const double step = 2.0 * M_PI / kSamples;
            double bestT = 0.0, best = distAt(0.0);
            for (int i = 1; i < kSamples; ++i) {
                const double t = i * step, v = distAt(t);
                if (v < best) { best = v; bestT = t; }
            }
            double lo = bestT - step, hi = bestT + step;
            for (int it = 0; it < 40; ++it) {   // üçlü arama: komşulukta tek tepeli
                const double m1 = lo + (hi - lo) / 3.0, m2 = hi - (hi - lo) / 3.0;
                if (distAt(m1) < distAt(m2)) hi = m2; else lo = m1;
            }
            return std::min(best, distAt(0.5 * (lo + hi)));
        }
        case CAT_POINT:
            return std::hypot(worldX - d.point.x, worldY - d.point.y);
        default:
            return 1e18;
    }
}

SelectionResult ShapeRepository::findShapeNearestBody(ShapeBox* box, float worldX, float worldY, float tolerance) {
    SelectionResult best;
    if (!box) return best;
    double bestDist = 1e18;
    bool bestIsConstruction = true;
    for (auto it = box->shapes.rbegin(); it != box->shapes.rend(); ++it) {
        SelectionResult c = (*it)->hitTest(worldX, worldY, tolerance);
        if (c.part == ShapeType::NONE || !c.bShape || !c.bShape->parent) continue;
        // Uzaklık parçaya değil ŞEKLİN KENDİSİNE (gövdesine): hangi parçasına isabet
        // ettiği önemsiz, kısıtlama zaten bütün şekle uygulanacak.
        const double dist = bodyDistance(box, c.bShape->parent, worldX, worldY);
        const bool cons = c.bShape->parent->isConstruction;
        if (!best.bShape || nearerBody(cons, dist, bestIsConstruction, bestDist)) {
            bestDist = dist; best = c; bestIsConstruction = cons;
        }
    }
    // SAF bir sorgu: seçimi DEĞİŞTİRMEZ (2026-11-06). Eskiden findShapeAt'ın toggle'ını
    // taşıyordu — kısıtlama modlarında dokunulan şekiller tek/çift dokunuşa göre seçili
    // kalıyor ya da sönüyor, kısıtlama uygulandıktan sonra da turuncu kalıyordu
    // (altıgen somun: dört daire birden). Vurguyu çağıran açıkça yönetir.
    return best;
}

// ► BAĞ MERKEZİ SİLİNİNCE BAĞ KALANLARA DEVREDİLİR (kullanıcı kararı 2026-12-24, metamorfik tohum 229). Eş Yarıçap / Eş Uzunluk /
// Paralel geçişlidir ama kayıtlar yıldız biçiminde: Dizi hepsini İLK parçaya bağlar, kullanıcı da çoğu kez aynı şekli tekrar seçer.
// Merkez silinince kalanların eşliği (ve merkeze yazılmış çap / uzunluk / adım ölçüsü) uyarısız düşüyordu; ortadaki silinince
// düşmüyordu. Yeni kayıtlar zaten SAĞLANAN bağlardır: geometri oynamaz. (FreeCAD 1.1.4 siler — denendi; bilerek ayrılıyoruz.)
static bool isAngleBetweenGuides(ShapeBox* box, const GeometricConstraint& gc);
static void handOverRelations(ShapeBox* box, const std::vector<Shape*>& toDelete) {
    const std::set<Shape*> dead(toDelete.begin(), toDelete.end());
    auto dying = [&](Shape* s) { return dead.count(s) > 0; };
    auto& gcs = box->geometricConstraints;

    // Türe göre bağlı küme: `seed`den o türün kenarlarıyla ulaşılan şekiller (ölenler üzerinden, istenirse geçmeden).
    auto component = [&](Shape* seed, GeometricConstraintType type, bool throughDead) {
        std::set<Shape*> seen{seed};
        for (std::vector<Shape*> todo{seed}; !todo.empty();) {
            Shape* s = todo.back(); todo.pop_back();
            for (const auto& gc : gcs) {
                if (gc.type != type || !gc.shape || !gc.shapeB) continue;
                Shape* o = gc.shape == s ? gc.shapeB : gc.shapeB == s ? gc.shape : nullptr;
                if (o && (throughDead || !dying(o)) && seen.insert(o).second) todo.push_back(o);
            }
        }
        return seen;
    };
    auto firstSurvivor = [&](const std::set<Shape*>& set, auto ok) -> Shape* {   // sahne sırası: sonuç belirlenimli
        for (Shape* s : box->shapes) if (!dying(s) && set.count(s) && ok(s)) return s;
        return nullptr;
    };

    // 1) Ölçüler (bağlar daha yerindeyken bakılır). Kümede aynı ölçüyü taşıyan biri kalıyorsa devretmeye gerek yok.
    auto hasOwn = [&](const std::set<Shape*>& set, GeometricConstraintType type) {
        return std::any_of(gcs.begin(), gcs.end(), [&](const GeometricConstraint& g) {
            return g.type == type && g.shape && !dying(g.shape) && set.count(g.shape) && (!g.shapeB || g.shapeB == g.shape);
        });
    };
    for (size_t i = 0; i < gcs.size(); ++i) {
        Shape* s = gcs[i].shape;
        if (!s || !dying(s)) continue;
        const GeometricConstraintType type = gcs[i].type;
        std::set<Shape*> peers;
        if (type == GC_LENGTH) peers = component(s, GC_EQUAL_LENGTH, true);
        else if (type == GC_RADIUS) peers = component(s, GC_EQUAL_RADIUS, true);
        // Yön yalnız Dizi / Aynala gibi araçların YARDIMCI çizgisinde devredilir (adımın yönü adım ölçüsünün parçası).
        else if ((type == GC_HORIZONTAL || type == GC_VERTICAL) && s->isConstruction) peers = component(s, GC_PARALLEL, true);
        else if ((type == GC_DISTANCE_H || type == GC_DISTANCE_V) && gcs[i].shapeB == s) {   // çizginin kendi yatay/dikey boyu
            const auto eq = component(s, GC_EQUAL_LENGTH, true);
            for (Shape* q : component(s, GC_PARALLEL, true)) if (eq.count(q)) peers.insert(q);
        } else continue;
        if (hasOwn(peers, type)) continue;
        Shape* heir = firstSurvivor(peers, [&](Shape* q) { return type == GC_RADIUS || dynamic_cast<Line*>(q); });
        if (!heir) continue;
        if (gcs[i].shapeB == s) {
            gcs[i].shapeB = heir;
            auto* o = dynamic_cast<Line*>(s); auto* n = dynamic_cast<Line*>(heir);
            if (o && n && (o->x2 - o->x1) * (n->x2 - n->x1) + (o->y2 - o->y1) * (n->y2 - n->y1) < 0)
                std::swap(gcs[i].gripA, gcs[i].gripB);   // ters çizilmiş eş: işaretli taraf aynı kalsın
        }
        gcs[i].shape = heir;
        gcs[i].labelAutoSlot = -1;
    }

    // Döndür'ün GÖRÜNEN tek adım açısı ölen omurgadaysa sıradaki gizli adım açısı görünür olur (önce aynı zincir, sonra aynı pivot).
    for (size_t i = 0; i < gcs.size(); ++i) {
        const GeometricConstraint lost = gcs[i];
        if (lost.hidden || !isAngleBetweenGuides(box, lost) || (!dying(lost.shape) && !dying(lost.shapeB))) continue;
        std::set<Shape*> chain{lost.shape, lost.shapeB};
        auto sameStep = [&](const GeometricConstraint& g) { return isAngleBetweenGuides(box, g) && std::fabs(g.value - lost.value) < 1e-4; };
        for (bool grew = true; grew;) {
            grew = false;
            for (const auto& g : gcs)
                if (sameStep(g) && chain.count(g.shape) != chain.count(g.shapeB)) { chain.insert(g.shape); chain.insert(g.shapeB); grew = true; }
        }
        const int pivot = box->findGroupFor(lost.shape, START_POINT);
        GeometricConstraint* heir = nullptr; bool heirInChain = false, shown = false;
        for (auto& g : gcs) {
            if (!sameStep(g) || dying(g.shape) || dying(g.shapeB) || box->findGroupFor(g.shape, START_POINT) != pivot) continue;
            const bool in = chain.count(g.shape) > 0;
            if (!g.hidden) { shown = true; break; }
            if (!heir || (in && !heirInChain)) { heir = &g; heirInChain = in; }
        }
        if (heir && !shown) { heir->hidden = heir->bulkHidden = false; heir->labelAutoSlot = -1; }
    }

    // 2) Bağın kendisi: ölen şekil yüzünden kopan parçalar ilk kalana bağlanır (parça başına TEK kayıt).
    for (GeometricConstraintType type : {GC_EQUAL_RADIUS, GC_EQUAL_LENGTH, GC_PARALLEL}) {
        std::set<Shape*> done;
        for (Shape* s : toDelete) {
            if (done.count(s)) continue;
            const auto whole = component(s, type, true);
            done.insert(whole.begin(), whole.end());
            Shape* root = firstSurvivor(whole, [](Shape*) { return true; });
            if (!root) continue;
            auto joined = component(root, type, false);
            while (Shape* next = firstSurvivor(whole, [&](Shape* q) { return !joined.count(q); })) {
                // Görünürlük: kopan parçanın ölenlere olan kayıtlarının hepsi gizliyse yenisi de gizli doğar.
                const auto part = component(next, type, false);
                bool hidden = true, bulk = true;
                for (const auto& g : gcs) {
                    if (g.type != type || !((part.count(g.shape) && dying(g.shapeB)) || (part.count(g.shapeB) && dying(g.shape)))) continue;
                    hidden = hidden && g.hidden; bulk = bulk && g.bulkHidden;
                }
                GeometricConstraint link{type, root, next};
                link.hidden = hidden; link.bulkHidden = hidden && bulk;
                gcs.push_back(link);
                joined.insert(part.begin(), part.end());
            }
        }
    }
}

// ► BOŞTA KALAN DİZİ OMURGASI (kullanıcı 2026-12-24: "yardımcı çizgi ise silinmedi"). Dizinin UÇTAKİ parçası silinince ona giden
// yardımcı çizgi (ArrayTool linkArray) sarkıyordu; o da silinir, adım ölçüsü handOverRelations ile sıradakine geçer. ORTADAKİ parça
// silinince omurgalar KALIR: iki yandaki parçaların aralığını onlar tutar. Kullanıcının kendi yardımcı çizgisi omurga sayılmaz.
static bool isArraySpine(ShapeBox* box, Shape* s) {
    auto* l = dynamic_cast<Line*>(s);
    if (!l || !l->isConstruction) return false;
    const int g0 = box->findGroupFor(s, START_POINT), g1 = box->findGroupFor(s, END_POINT);
    if (g0 < 0 || g1 < 0 || g0 == g1) return false;
    bool par = false, eq = false, len = false, dir = false, dh = false, dv = false;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.shape != s && gc.shapeB != s) continue;
        Shape* o = gc.shape == s ? gc.shapeB : gc.shape;
        const bool guide = o && o != s && o->isConstruction;
        par |= gc.type == GC_PARALLEL && guide;
        eq  |= gc.type == GC_EQUAL_LENGTH && guide;
        len |= gc.type == GC_LENGTH;
        dir |= gc.type == GC_HORIZONTAL || gc.type == GC_VERTICAL;
        dh  |= gc.type == GC_DISTANCE_H && o == s;
        dv  |= gc.type == GC_DISTANCE_V && o == s;
    }
    if (par && eq) return true;                       // adım omurgasına (ya da öbür omurgalara) bağlı
    if (!((len && dir) || (dh && dv))) return false;
    // İki parçalık dizinin tek omurgası: iki ucunda birbirinin ötelenmişi olan iki şeklin AYNI ucu.
    for (const auto& a : box->coincidentGroups[g0].members) {
        if (a.first->isConstruction) continue;
        for (const auto& b : box->coincidentGroups[g1].members) {
            if (b.first->isConstruction || a.first == b.first || a.second != b.second) continue;
            const auto da = a.first->getIntersectionData(), db = b.first->getIntersectionData();
            if (da.category != db.category) continue;
            const double eps = 1e-3;
            if (da.category == CAT_RING && std::fabs(da.ring.radius - db.ring.radius) < eps) return true;
            if (da.category == CAT_ARC && std::fabs(da.arc.radius - db.arc.radius) < eps) return true;
            if (da.category == CAT_POINT) return true;
            if (da.category == CAT_LINE && std::hypot((da.line.x2 - da.line.x1) - (db.line.x2 - db.line.x1),
                                                      (da.line.y2 - da.line.y1) - (db.line.y2 - db.line.y1)) < eps) return true;
        }
    }
    return false;
}

// Döndür'ün omurgaları (RotateTool linkPolar) pivottan çıkar: ortak başlangıç, aralarında Eş Uzunluk ve sıradakiyle adım AÇISI.
static bool isAngleBetweenGuides(ShapeBox* box, const GeometricConstraint& gc) {
    if (gc.type != GC_ANGLE || !gc.shape || !gc.shapeB || !gc.shape->isConstruction || !gc.shapeB->isConstruction) return false;
    const int ga = box->findGroupFor(gc.shape, START_POINT);
    return ga >= 0 && ga == box->findGroupFor(gc.shapeB, START_POINT);
}
static bool isPolarSpoke(ShapeBox* box, Shape* s) {
    if (!dynamic_cast<Line*>(s) || !s->isConstruction) return false;
    bool eq = false, ang = false;
    for (const auto& gc : box->geometricConstraints) {
        if (gc.shape != s && gc.shapeB != s) continue;
        Shape* o = gc.shape == s ? gc.shapeB : gc.shape;
        eq  |= gc.type == GC_EQUAL_LENGTH && o && o != s && o->isConstruction;
        ang |= isAngleBetweenGuides(box, gc);
    }
    return eq && ang;
}

static void addDanglingSpines(ShapeBox* box, std::vector<Shape*>& toDelete) {
    std::set<Shape*> dead(toDelete.begin(), toDelete.end());
    std::vector<Shape*> spines;
    for (Shape* s : box->shapes) if (!dead.count(s) && isArraySpine(box, s)) spines.push_back(s);
    std::vector<Shape*> spokes;
    for (Shape* s : box->shapes) if (!dead.count(s) && isPolarSpoke(box, s)) spokes.push_back(s);
    std::set<Shape*> spineSet(spines.begin(), spines.end());
    spineSet.insert(spokes.begin(), spokes.end());
    // Kullanıcı omurganın KENDİSİNE bir şey bağladıysa (başka şekille kısıt; Döndür'de ayrıca yön ya da konum kısıtı) omurga kalır.
    auto userHeld = [&](Shape* s, bool spoke) {
        for (const auto& gc : box->geometricConstraints) {
            if (gc.shape != s && gc.shapeB != s && gc.axisShape != s) continue;
            Shape* o = gc.shape == s ? gc.shapeB : gc.shape;
            if (o && o != s) { if (!dead.count(o) && !spineSet.count(o)) return true; }
            else if (spoke && gc.type != GC_LENGTH) return true;   // uzunluk eşlere devredilir (handOverRelations)
        }
        return false;
    };
    // Düğüm (çakışık grup) tutuluyor mu: eksene / orijine sabit, omurga olmayan bir şekil duruyor ya da ucunda başka bir kısıt var.
    auto held = [&](int g) {
        const auto& grp = box->coincidentGroups[g];
        if (grp.pin != CMC_GRIP) return true;
        for (const auto& m : grp.members) {
            if (dead.count(m.first)) continue;
            if (!spineSet.count(m.first)) return true;
            for (const auto& gc : box->geometricConstraints) {
                if (gc.shape == gc.shapeB) continue;   // omurganın kendi adım ölçüsü
                Shape* other = gc.shape == m.first ? gc.shapeB : gc.shape;
                if (((gc.shape == m.first && gc.gripA == m.second) || (gc.shapeB == m.first && gc.gripB == m.second)) &&
                    !(other && dead.count(other))) return true;
            }
        }
        return false;
    };
    auto touchedByDelete = [&](int g) {
        for (const auto& m : box->coincidentGroups[g].members) if (dead.count(m.first)) return true;
        return false;
    };
    for (bool changed = true; changed;) {
        changed = false;
        for (Shape* s : spines) {
            if (dead.count(s)) continue;
            const int g[2] = {box->findGroupFor(s, START_POINT), box->findGroupFor(s, END_POINT)};
            for (int e = 0; e < 2; ++e) {
                if (!touchedByDelete(g[e]) || held(g[e]) || userHeld(s, false)) continue;
                // Bu düğümden BAŞKA bir düğüme giden omurga varsa zincirin ortasıdır → kalır (ikiz omurgalar aynı yere gider).
                bool through = false;
                for (const auto& m : box->coincidentGroups[g[e]].members) {
                    if (m.first == s || dead.count(m.first)) continue;
                    const int far = box->findGroupFor(m.first, m.second == START_POINT ? END_POINT : START_POINT);
                    through |= far != g[1 - e];
                }
                if (through) continue;
                dead.insert(s); toDelete.push_back(s); changed = true;
                break;
            }
        }
        // Döndür: açı zincirinin UCUNDAKİ omurga, ucu boşsa gider; ortadaki kalır (iki yanın açısını o taşır).
        for (Shape* s : spokes) {
            if (dead.count(s)) continue;
            const int ge = box->findGroupFor(s, END_POINT);
            bool touched = ge >= 0 && touchedByDelete(ge);
            std::set<Shape*> alive;
            for (const auto& gc : box->geometricConstraints) {
                if ((gc.shape != s && gc.shapeB != s) || !isAngleBetweenGuides(box, gc)) continue;
                Shape* o = gc.shape == s ? gc.shapeB : gc.shape;
                if (dead.count(o)) touched = true; else alive.insert(o);
            }
            if (!touched || alive.size() > 1 || userHeld(s, true)) continue;
            if (ge >= 0 && held(ge)) {
                // Ucunda bir kopya duruyor. Dizi tek kopyaya indiyse ve omurga hiç ölçü taşımıyorsa artık bir işlevi yok.
                const bool measured = std::any_of(box->geometricConstraints.begin(), box->geometricConstraints.end(), [&](const GeometricConstraint& gc) {
                    return gc.type == GC_LENGTH && gc.shape && (gc.shape == s || std::any_of(box->geometricConstraints.begin(), box->geometricConstraints.end(),
                        [&](const GeometricConstraint& e) { return e.type == GC_EQUAL_LENGTH && ((e.shape == s && e.shapeB == gc.shape) || (e.shapeB == s && e.shape == gc.shape)); }));
                });
                if (!alive.empty() || measured) continue;
            }
            dead.insert(s); toDelete.push_back(s); changed = true;
        }
    }
}

void ShapeRepository::deleteSelected(ShapeBox* box) {
    std::vector<Shape*> toDelete;
    for (auto* s : box->shapes) {
        if (s->isSelected()) toDelete.push_back(s);
    }
    if (toDelete.empty()) return;

    // Seçili TÜRETİLMİŞ kesişim noktaları ayrı yoldan gider (2026-10-08, ASan ile
    // ölçüldü). Onların sahibi kayıttır: aşağıdaki removeIntersectionsOf bir çizgiyi
    // silerken onun noktalarını da `delete` ediyor — kutu seçimi çizgiyi VE noktasını
    // birlikte seçtiğinde nokta ikinci kez silinip çöküyordu. Yalnızca nokta
    // silindiğinde de kayıt sarkan işaretçiyi tutmaya devam ediyordu. Kesişim
    // noktasını silmek ÇİFTİ unutmak demek; yoksa bir sonraki recalc onu geri getirir.
    std::vector<Shape*> derived;
    toDelete.erase(std::remove_if(toDelete.begin(), toDelete.end(), [&](Shape* s) {
        if (!isDerivedIntersectionPoint(box, s)) return false;
        derived.push_back(s);
        return true;
    }), toDelete.end());
    IntersectionManager::removeRecordsContaining(box, derived);

    // Kademeli silme: silinen bir çizgi bir Fillet yayına teğetse ya da bir
    // Chamfer çizgisine çakışıksa, o köşe artifact'i de BİRLİKTE silinir —
    // yoksa köşenin diğer çizgisi kalsa bile artık anlamsız olan "yarım
    // fillet/chamfer" sahnede yetim kalırdı. Index tabanlı döngü: toDelete
    // döngü SIRASINDA büyüyor (yeni eklenen artifact'ler de -teorik olarak- bir
    // sonraki taramada kendi eşleriyle karşılaştırılsın diye), bu yüzden
    // range-based for KULLANILMAZ.
    for (size_t i = 0; i < toDelete.size(); ++i) {
        // Sanal köşe çizgi–yay köşesinde de açılıyor (28. teknik resim): yay silinince de gitmeli.
        if (dynamic_cast<Arc*>(toDelete[i]))
            for (auto* vc : CornerArtifacts::findVirtualCornersForLine(box, toDelete[i]))
                if (std::find(toDelete.begin(), toDelete.end(), vc) == toDelete.end()) toDelete.push_back(vc);
        auto* line = dynamic_cast<Line*>(toDelete[i]);
        if (!line) continue;
        for (auto* arc : CornerArtifacts::findFilletArcsForLine(box, line))
            if (std::find(toDelete.begin(), toDelete.end(), arc) == toDelete.end()) toDelete.push_back(arc);
        for (auto* cham : CornerArtifacts::findChamferLinesForLine(box, line))
            if (std::find(toDelete.begin(), toDelete.end(), cham) == toDelete.end()) toDelete.push_back(cham);
        for (auto* vc : CornerArtifacts::findVirtualCornersForLine(box, line))
            if (std::find(toDelete.begin(), toDelete.end(), vc) == toDelete.end()) toDelete.push_back(vc);
    }

    addDanglingSpines(box, toDelete);

    // ► UCA BAĞLI KISIT, UÇ SİLİNMEYEN BİR ÇAKIŞIK ORTAKTA YAŞIYORSA ORTAĞA TAŞINIR (2026-11-27, metamorfik test; Kırp'taki
    // kuralın aynısı, editing/TrimTool.cpp). Köşedeki ölçü hangi kenarın ucuna bağlıysa o kenar silinince düşüyordu.
    auto dying = [&](Shape* q) { return std::find(toDelete.begin(), toDelete.end(), q) != toDelete.end(); };
    auto isPointGrip = [](ShapeType g) {
        return g == START_POINT || g == END_POINT || g == CENTER_POINT_ARC || g == CENTER_POINT_RING || g == BODY_POINT;
    };
    for (auto& gc : box->geometricConstraints) {
        const bool gripType = gc.type == GC_POINT_ON_SHAPE || gc.type == GC_FIXED_POINT || gc.type == GC_DISTANCE_H ||
                              gc.type == GC_DISTANCE_V || gc.type == GC_DISTANCE_DIRECT;   // Simetri hariç (Kırp ile aynı)
        if (!gripType) continue;
        auto rehome = [&](Shape*& sh, ShapeType& grip) {
            if (!sh || !dying(sh) || !isPointGrip(grip)) return;
            const int gi = box->findGroupFor(sh, grip);
            if (gi < 0) return;
            for (const auto& m : box->coincidentGroups[gi].members)
                if (!dying(m.first)) { sh = m.first; grip = m.second; return; }
        };
        Shape* sa = gc.shape; ShapeType ga = gc.gripA; Shape* sb = gc.shapeB; ShapeType gb = gc.gripB;
        rehome(sa, ga);
        if (gc.type != GC_POINT_ON_SHAPE) rehome(sb, gb);   // Nokta-Şekil'de shapeB eğridir, nokta değil
        if (sb && sa == sb && ga == gb) continue;            // kendine ölçü olurdu: eski hâliyle silinsin
        if (gc.shape == gc.shapeB && ((sa && dying(sa)) || (sb && dying(sb)))) continue;   // tek ucu taşınabildi: handOverRelations
        gc.shape = sa; gc.gripA = ga; gc.shapeB = sb; gc.gripB = gb;
    }

    handOverRelations(box, toDelete);

    for (auto* s : toDelete) {
        box->removeConstraintsFor(s);
        box->removeIntersectionsOf(s);
    }

    for (auto* s : toDelete) {
        box->shapes.erase(std::remove(box->shapes.begin(), box->shapes.end(), s), box->shapes.end());
        s->clearGPU();   // VAO / VBO'lar silinmeden şekil siliniyordu (GL thread: JNI deleteSelected queueEvent ile gelir)
        delete s;
        box->size--;
    }

    box->points.clear();
    box->bodies.clear();
    for (auto* s : box->shapes) {
        s->getSubShapes(box->points, box->bodies);
    }

    box->pushState();
}

void ShapeRepository::selectInBox(ShapeBox* box, float minX, float minY, float maxX, float maxY) {
    auto inBox = [&](float x, float y) { return x >= minX && x <= maxX && y >= minY && y <= maxY; };
    for (auto* s : box->shapes) {
        // Kutu seçimi TEK hit-test yolu değil (hitTest'i hiç çağırmaz), bu yüzden
        // gizli yardımcı geometri guard'ı burada AYRICA gerekiyor.
        if (!s->isVisible()) continue;
        bool hit = false;
        if (auto* line = dynamic_cast<Line*>(s)) {
            hit = inBox(line->x1, line->y1) || inBox(line->x2, line->y2);
        } else if (auto* arc = dynamic_cast<Arc*>(s)) {
            hit = inBox(arc->getCenterX(), arc->getCenterY()) ||
                  inBox(arc->body->getStartX(), arc->body->getStartY()) ||
                  inBox(arc->body->getEndX(), arc->body->getEndY());
        } else if (auto* ring = dynamic_cast<Ring*>(s)) {
            hit = inBox(ring->getCenterX(), ring->getCenterY());
        } else if (auto* ellipse = dynamic_cast<Ellipse*>(s)) {
            hit = inBox(ellipse->cx, ellipse->cy);
        } else if (auto* point = dynamic_cast<Point*>(s)) {
            hit = inBox(point->x, point->y);
        }
        if (!hit) continue;
        selectWholeShape(s);
    }
}

// Bir şekli TÜMÜYLE seçili yapar: gövde İLE grip noktalarının HEPSİ. "Bu şekli seç"
// niyeti tek bir grip'e hassas dokunmadan farklıdır; kullanıcı 2026-08-25'te kutu
// seçiminde uç noktalarının turuncu olmadığını fark edip bildirdi.
// (Kutu Seçimi ve Kısıtlama Listesi paneli ORTAK kullanıyor — panelde bir satıra
// dokunmak o kısıtlamanın referans verdiği şekilleri seçili yapıyor.)
SelectedPart ShapeRepository::selectedPart(ShapeBox* box) {
    SelectedPart out;
    if (!box) return out;
    Shape* only = nullptr;
    for (auto* s : box->shapes) if (s->isSelected()) { ++out.count; only = s; }
    if (out.count == 0) return out;
    std::vector<BasicShape*> points, bodies;
    only->getSubShapes(points, bodies);
    BasicShape* picked = nullptr; int n = 0;
    for (auto* p : points) if (p && p->isSelected) { picked = p; ++n; }
    bool body = false;
    for (auto* b : bodies) if (b && b->isSelected) body = true;
    out.sel.bShape = bodies.empty() ? points.front() : bodies.front();
    out.sel.part = out.sel.bShape->shape_type;
    if (out.count > 1) return out;
    out.derived = isDerivedIntersectionPoint(box, only);
    if (!bodies.empty() && !body && n == 1) { out.grip = true; out.sel.bShape = picked; out.sel.part = picked->shape_type; }
    else if (dynamic_cast<Ring*>(only)) { out.sel.bShape = points.front(); out.sel.part = CENTER_POINT_RING; }  // gövdeden çekmek yarıçapı değiştirirdi
    return out;
}

void ShapeRepository::selectWholeShape(Shape* s) {
    if (!s) return;
    if (auto* line = dynamic_cast<Line*>(s)) {
        line->body->isSelected = true;
        line->startPoint->isSelected = true;
        line->endPoint->isSelected = true;
    } else if (auto* arc = dynamic_cast<Arc*>(s)) {
        arc->body->isSelected = true;
        arc->centerPoint->isSelected = true;
        if (arc->startPoint) arc->startPoint->isSelected = true;
        if (arc->endPoint) arc->endPoint->isSelected = true;
    } else if (auto* ring = dynamic_cast<Ring*>(s)) {
        ring->body->isSelected = true;
        ring->centerPoint->isSelected = true;
    } else if (auto* ellipse = dynamic_cast<Ellipse*>(s)) {
        ellipse->body->isSelected = true;
        ellipse->centerPoint->isSelected = true;
        ellipse->rxPoint->isSelected = true;
        ellipse->ryPoint->isSelected = true;
    } else if (auto* point = dynamic_cast<Point*>(s)) {
        point->body->isSelected = true;
    }
}

// Bir şekli TÜMÜYLE (dx,dy) kadar öteler — çözücüye HİÇ girmez, her tipin KENDİ "tüm
// şekli taşıyan" grip'i üzerinden (Line/Arc/Point: BODY_*, Ring/Ellipse: BODY_RING
// yarıçap değiştirdiğinden MERKEZ grip'i kullanılır). Array/Offset/Mirror kopyalarıyla
// AYNI "saf geometri" ilkesi: seçili şekiller arasındaki coincidence AYNI delta'yla
// otomatik korunur, ama seçim DIŞINDAKİ bir şekle olan coincidence bu sürüklemeyi
// TAKİP ETMEZ (bilinçli v1 sınırı).
static void translateOneShape(Shape* s, double dx, double dy) {
    if (auto* line = dynamic_cast<Line*>(s)) {
        line->updateFromGrip(BODY_LINE, line->x1 + dx, line->y1 + dy, 0.0f, 0.0f);
    } else if (auto* arc = dynamic_cast<Arc*>(s)) {
        arc->updateFromGrip(BODY_ARC, arc->getCenterX() + dx, arc->getCenterY() + dy, 0.0f, 0.0f);
    } else if (auto* ring = dynamic_cast<Ring*>(s)) {
        ring->updateFromGrip(CENTER_POINT_RING, ring->getCenterX() + dx, ring->getCenterY() + dy, 0.0f, 0.0f);
    } else if (auto* ellipse = dynamic_cast<Ellipse*>(s)) {
        ellipse->updateFromGrip(CENTER_POINT_ELLIPSE, ellipse->cx + dx, ellipse->cy + dy, 0.0f, 0.0f);
    } else if (auto* point = dynamic_cast<Point*>(s)) {
        point->updateFromGrip(BODY_POINT, point->x + dx, point->y + dy, 0.0f, 0.0f);
    } else {
        return;
    }
    s->setupGPU();
}

// Kutu seçimiyle TOPLU taşıma. 2026-09-01'e kadar SAF GEOMETRİYDİ: çözücüye hiç
// girmiyordu ve seçili olmayan geometriye bağlı kısıtlamaları ihlal edip öyle
// BIRAKIYORDU. Ölçüldü (tarama, 2026-09-01): iki çizgiden yalnızca birini taşımak
// eklemi 50 birim açıyor, Sabit Noktalı bir şeklin çivili ucu (0,0) → (40,30) gidiyor,
// Nokta-Şekil-Üzerinde bacağı raydan 45 birim kopuyor — ve `ACTION_UP`'ta yalnızca
// `pushState()` çağrıldığı için bu bozuk durum GEÇMİŞE yazılıyordu.
//
// Kullanıcı kararı (2026-09-01): *"toplu taşımada da tam kısıtlı şekil kıpırdamasın,
// kısıtları çözsün."* İki değişiklik:
//
//   1. TAM KISITLI şekiller HİÇ ötelenmez. Sıfır serbestlikleri var; tek-şekil
//      sürüklemesine aynı kapı zaten eklenmişti (`enforceConstraintsStrict`in başındaki
//      `isFullyConstrained` kontrolü) ama toplu taşıma o yoldan HİÇ geçmiyordu.
//   2. Öteleme sonrası kısıtlamalar ÇÖZÜLÜR — etkilenen her bağlı bileşen için BİR kez.
//      Çözüm, taşınan bir şekil ÇAPA alınarak yapılır: böylece seçili olmayan komşular
//      taşınan gruba UYAR (geri çekmek yerine peşinden gelir), tek-şekil sürüklemesinin
//      davranışıyla aynı ruhta.
//
// Seçim İÇİNDEKİ kısıtlamalar zaten korunur (hepsi AYNI delta ile gidiyor); bozulan
// yalnızca seçim SINIRINI geçen kısıtlamalardır, çözüm de onları toparlar.
void ShapeRepository::translateSelectedBy(ShapeBox* box, double dx, double dy) {
    if (!box) return;
    std::vector<Shape*> moved;
    for (auto* s : box->shapes) {
        if (!s->isSelected()) continue;
        if (s->isFullyConstrained) continue;   // sıfır serbestlik: kıpırdamaz
        translateOneShape(s, dx, dy);
        moved.push_back(s);
    }
    if (moved.empty()) return;
    if (box->coincidentGroups.empty() && box->geometricConstraints.empty()) return;

    // Etkilenen her bağlı bileşeni BİR kez çöz. Taşınan şekil TÜMÜYLE DONDURULUR
    // (`wholeShapeFixed = true`): komşular ona UYAR, o yeniden biçimlenmez.
    //
    // Dondurmadan çözmek DENENDİ ve KÖTÜ: en-küçük-kareler düzeltmeyi taşınan şeklin
    // kanallarına da yayıyor — ölçüldü, raya bağlı bir bacağı 40 birim taşıyınca eklem
    // raya dönüyor ama bacağın SERBEST ucu (60,100)'den (117,138)'e uçuyor ve bacak
    // 69 → 138 birime uzuyordu. (Aynı "düzeltme tüm kanallara yayılıyor" sorunu
    // PointOnShapeConstraint'te de belgeli.)
    //
    // Reddedilme (gerçek çelişki) YUTULUR: geometri ötelenmiş-ama-çözülmemiş haline
    // döner, yani en kötü ihtimalle ESKİ davranış elde edilir. Toplu taşımayı bir
    // uyarıyla kesmek kullanıcıyı ortada bırakırdı.
    std::set<Shape*> done;
    for (Shape* seed : moved) {
        if (done.count(seed)) continue;
        std::vector<Shape*> comp;
        ConstraintSolver::collectSubgraph(box, seed, comp);
        for (Shape* m : comp) done.insert(m);
        ConstraintSolver::solveAndCommitOrReject(box, seed, seed, /*wholeShapeFixed=*/true,
                                                 NONE, "");
    }
    box->pendingConstraintWarning.clear();
}

void ShapeRepository::translateSubgraphBy(ShapeBox* box, Shape* anchor, double dx, double dy,
                                          Shape* exclude) {
    if (!box || !anchor) return;
    std::vector<Shape*> subgraph;
    ConstraintSolver::collectSubgraph(box, anchor, subgraph);
    for (auto* s : subgraph) if (s != exclude) translateOneShape(s, dx, dy);
}

void ShapeRepository::translateOneShapeBy(Shape* s, double dx, double dy) {
    translateOneShape(s, dx, dy);
}

void ShapeRepository::toggleConstructionSelected(ShapeBox* box) {
    bool changed = false;
    for (auto* s : box->shapes) {
        if (s->isSelected()) {
            s->isConstruction = !s->isConstruction;
            // "Yardımcı Göster/Gizle" KAPALIYKEN bir şekli yardımcı yapmak onu anında
            // görünmez kılar; seçili bırakmak görünmeyen bir hedef yaratırdı.
            if (!s->isVisible()) s->clearSelection();
            changed = true;
        }
    }
    if (changed) box->pushState();
}

void ShapeRepository::clearAllSelections(ShapeBox* box) {
    for (auto s : box->shapes) s->clearSelection();
}

// `keep` DIŞINDAKİ her şeklin seçimini temizler. Tek-şekil sürüklemesi başlarken
// kullanılır: seçimin SESSİZCE birikmesini engeller (bkz. InputHandler::handleMove).
void ShapeRepository::clearSelectionsExcept(ShapeBox* box, Shape* keep) {
    for (auto s : box->shapes) if (s != keep) s->clearSelection();
}

// getIntersectionData() zaten TÜM şekil tiplerini (Point/Line/Arc/Ring/Ellipse) tek
// bir union altında topluyor (Kesişim hesaplamaları için var) — Özellikler paneli
// bunu OLDUĞU GİBİ yeniden kullanıyor, yeni bir dynamic_cast zinciri yazmaya gerek yok.
static std::string formatShapeInfo(Shape* s) {
    IntersectionData d = s->getIntersectionData();
    std::ostringstream os;
    os << std::fixed << std::setprecision(kDisplayDecimals);
    switch (d.category) {
        case CAT_POINT:
            os << TR("Nokta\nX: ", "Point\nX: ") << displayValue(d.point.x) << "\nY: " << displayValue(d.point.y);
            break;
        case CAT_LINE:
            os << TR("Çizgi\nBaşlangıç: (", "Line\nStart: (") << displayValue(d.line.x1) << ", " << displayValue(d.line.y1) << ")\n"
               << TR("Bitiş: (", "End: (") << displayValue(d.line.x2) << ", " << displayValue(d.line.y2) << ")";
            break;
        case CAT_ARC: {
            constexpr float kRadToDeg = 180.0f / (float) M_PI;
            os << TR("Yay\nMerkez: (", "Arc\nCenter: (") << displayValue(d.arc.cx) << ", " << displayValue(d.arc.cy) << ")\n"
               << TR("Yarıçap: ", "Radius: ") << d.arc.radius << "\n"
               << TR("Başlangıç Açısı: ", "Start Angle: ") << (d.arc.startAngle * kRadToDeg) << "°\n"
               << TR("Açı Aralığı: ", "Sweep Angle: ") << (d.arc.sweepAngle * kRadToDeg) << "°";
            break;
        }
        case CAT_RING:
            os << TR("Daire\nMerkez: (", "Circle\nCenter: (") << displayValue(d.ring.cx) << ", " << displayValue(d.ring.cy) << ")\n"
               << TR("Yarıçap: ", "Radius: ") << d.ring.radius;
            break;
        case CAT_ELLIPSE:
            os << TR("Elips\nMerkez: (", "Ellipse\nCenter: (") << displayValue(d.ellipse.cx) << ", " << displayValue(d.ellipse.cy) << ")\n"
               << TR("Yatay Yarı-eksen: ", "Horizontal Semi-axis: ") << d.ellipse.rx << "\n"
               << TR("Dikey Yarı-eksen: ", "Vertical Semi-axis: ") << d.ellipse.ry;
            break;
    }
    return os.str();
}

// Seçili parça bir GRIP ise panel yalnızca O NOKTANIN konumunu gösterir — şeklin
// ölçüleri değil (2026-08-30 kullanıcı isteği: "bir şeklin noktasına dokunduğumda
// sadece nokta pozisyonunu, gövdesine dokunduğumda boyut ve pozisyon gibi bilgileri
// görmek"). Etiket hangi grip olduğunu söyler; konumun kendisi zaten `getGripPosition`
// ile alınır (grip konumlarının TEK kaynağı orası, burada ikinci bir hesap yok).
static std::string formatGripInfo(const ShapeBox* box, Shape* s, ShapeType part) {
    const char* label;
    switch (part) {
        case START_POINT:           label = TR("Başlangıç Noktası", "Start Point"); break;
        case END_POINT:             label = TR("Bitiş Noktası", "End Point");     break;
        case CENTER_POINT_ARC:
        case CENTER_POINT_RING:
        case CENTER_POINT_ELLIPSE:  label = TR("Merkez Noktası", "Center Point");    break;
        case RX_POINT:              label = TR("Yatay Yarı-eksen Ucu", "Horizontal Semi-axis End"); break;
        case RY_POINT:              label = TR("Dikey Yarı-eksen Ucu", "Vertical Semi-axis End"); break;
        default:                    label = TR("Nokta", "Point");             break;
    }
    double gx, gy;
    if (!box->getGripPosition(s, part, gx, gy)) return "";
    std::ostringstream os;
    os << std::fixed << std::setprecision(kDisplayDecimals);
    os << label << "\nX: " << displayValue(gx) << "\nY: " << displayValue(gy);
    return os.str();
}

static bool isGripPart(ShapeType part) {
    switch (part) {
        case START_POINT: case END_POINT:
        case CENTER_POINT_ARC: case CENTER_POINT_RING: case CENTER_POINT_ELLIPSE:
        case RX_POINT: case RY_POINT:
            return true;
        default:
            return false;   // gövdeler ve BODY_POINT (Nokta zaten yalnızca konumdur)
    }
}

std::string ShapeRepository::getSelectedShapeInfo(const ShapeBox* box) {
    Shape* selected = nullptr;
    int count = 0;
    for (auto* s : box->shapes) {
        if (s->isSelected()) {
            selected = s;
            if (++count > 1) return ""; // birden fazla seçiliyse panel gizlenir
        }
    }
    if (count != 1) return "";
    ShapeType part = selected->selectedPart();
    if (isGripPart(part)) return formatGripInfo(box, selected, part);
    return formatShapeInfo(selected);
}

void ShapeRepository::clear(ShapeBox* box) {
    box->coincidentGroups.clear();
    box->geometricConstraints.clear();
    box->intersectionRecords.clear();
    for (auto s : box->shapes) {
        s->clearGPU();
        delete s;
    }
    box->shapes.clear();
    box->points.clear();
    box->bodies.clear();
    box->size = 0;
}
