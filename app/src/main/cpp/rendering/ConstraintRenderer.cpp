#include <vector>
#include "../constraints/ConstraintVisibility.h"
#include "ConstraintRenderer.h"
#include <cstdio>
#include "../editing/CornerArtifacts.h"
#include "ConstraintHitTester.h"
#include "Text7SegmentRenderer.h"
#include "DimensionLabelLayout.h"
#include <cmath>

// Kısıtlamanın referans verdiği şekillerden HERHANGİ BİRİ gizliyse ikon/ölçü de
// çizilmez. Gerekçe geçen oturumun "teğetlik ikonu boşlukta duruyor" dersiyle aynı:
// altındaki geometri görünmüyorken duran bir işaret, hiçbir şeyin geçmediği yeri
// işaretler. Kısıtlamanın KENDİSİ elbette yürürlükte kalır (bkz. Shape::showConstruction).
static bool refersToHidden(const GeometricConstraint& gc) {
    return (gc.shape && !gc.shape->isVisible()) || (gc.shapeB && !gc.shapeB->isVisible());
}

static bool groupRefersToHidden(const CoincidentGroup& g) {
    for (const auto& m : g.members) if (m.first && !m.first->isVisible()) return true;
    return false;
}

void ConstraintRenderer::drawConstraints(ShapeBox* box, float zoomLevel, GLuint shaderProgram,
                                         const float* view) {
    if (!box) return;
    // Ölçü etiketlerini çakışmayacak şekilde yerleştir (her karede; zoom değişince de
    // doğru kalsın diye). Çizim ve dokunma bu karenin sonucunu okur.
    DimensionLabelLayout::Box viewBox{};
    if (view) viewBox = {view[0], view[1], view[2], view[3]};
    DimensionLabelLayout::layout(box, zoomLevel, view ? &viewBox : nullptr);
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsSelected"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstrained"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstruction"), 0);

    // ── Coincident: kırmızı kare ────────────────────────────────────────────
    for (const auto& g : box->coincidentGroups) {
        if (constraint_view::isHidden(g)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (groupRefersToHidden(g)) continue;   // gizli yardımcı geometriye ait
        if (g.members.empty()) continue;
        double mxd, myd;
        if (!box->getGripPosition(g.members[0].first, g.members[0].second, mxd, myd)) continue;
        drawCoincidentIcon(static_cast<float>(mxd), static_cast<float>(myd), zoomLevel);
    }

    // ── Geometrik: turuncu bracket ikonu ─────────────────────────────────────
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_HORIZONTAL && gc.type != GC_VERTICAL) continue;
        float cx, cy;
        if (!ConstraintHitTester::constraintIconAnchor(gc, 0, zoomLevel, cx, cy)) continue;
        drawHVIcon(gc.type == GC_HORIZONTAL, cx, cy, zoomLevel);
    }

    // ── Çift-şekil kısıtlamalar: sarı ikon (her iki çizgide) ────────────────
    auto drawPairIcon = [&](Line* line, GeometricConstraintType type, float mx, float my) {
        float lx2 = line->x2 - line->x1, ly2 = line->y2 - line->y1;
        float ll = std::sqrt(lx2 * lx2 + ly2 * ly2);
        if (ll < 1e-6f) return;

        float s2 = 2.5f / zoomLevel;
        float g  = 1.5f / zoomLevel;
        const float cr2 = 1.0f, cg2 = 0.9f, cb2 = 0.0f;

        float verts2[32];
        auto sv2 = [&](int vi, float x, float y) {
            int b = vi * 8;
            verts2[b+0]=x; verts2[b+1]=y; verts2[b+2]=0.f;
            verts2[b+3]=cr2; verts2[b+4]=cg2; verts2[b+5]=cb2;
            verts2[b+6]=0.f; verts2[b+7]=0.f;
        };

        if (type == GC_PARALLEL) {
            float ux = lx2 / ll, uy = ly2 / ll;
            float ox = -uy * g, oy = ux * g;
            sv2(0, mx + ox - ux*s2, my + oy - uy*s2);
            sv2(1, mx + ox + ux*s2, my + oy + uy*s2);
            sv2(2, mx - ox - ux*s2, my - oy - uy*s2);
            sv2(3, mx - ox + ux*s2, my - oy + uy*s2);
        } else {
            sv2(0, mx - s2, my + g); sv2(1, mx + s2, my + g);
            sv2(2, mx - s2, my - g); sv2(3, mx + s2, my - g);
        }
        Text7SegmentRenderer::drawTempLines(verts2, 4, 8);
    };

    // Eş Yarıçap (GC_EQUAL_RADIUS): GC_EQUAL_LENGTH ile AYNI "çift çubuk" ikonu, ama
    // yön bir Line'dan gelmediği (daire simetrik) için drawPairIcon'un Line* alan
    // imzasını kullanmıyor — direkt aynı çift-çubuk çizimi.
    auto drawEqualBarIcon = [&](float mx, float my) {
        float s2 = 2.5f / zoomLevel;
        float g  = 1.5f / zoomLevel;
        const float cr2 = 1.0f, cg2 = 0.9f, cb2 = 0.0f;
        float verts2[32];
        auto sv2 = [&](int vi, float x, float y) {
            int b = vi * 8;
            verts2[b+0]=x; verts2[b+1]=y; verts2[b+2]=0.f;
            verts2[b+3]=cr2; verts2[b+4]=cg2; verts2[b+5]=cb2;
            verts2[b+6]=0.f; verts2[b+7]=0.f;
        };
        sv2(0, mx - s2, my + g); sv2(1, mx + s2, my + g);
        sv2(2, mx - s2, my - g); sv2(3, mx + s2, my - g);
        Text7SegmentRenderer::drawTempLines(verts2, 4, 8);
    };
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_EQUAL_RADIUS) continue;
        for (int side = 0; side < 2; ++side) {
            float mx, my;
            if (!ConstraintHitTester::constraintIconAnchor(gc, side, zoomLevel, mx, my)) continue;
            drawEqualBarIcon(mx, my);
        }
    }

    // Eş Merkezli (GC_CONCENTRIC): pembe "+" işareti, merkezin ÜZERİNDE (çözüldükten
    // sonra iki şeklin merkezi çakıştığı için iki side aynı noktaya çizer).
    auto drawConcentricIcon = [&](float mx, float my) {
        float s5 = 3.0f / zoomLevel;
        const float cr5 = 1.0f, cg5 = 0.3f, cb5 = 0.7f;
        float verts5[32]; // 4 vertex * 8 float/vertex (verts3'ün 2-vertex X işaretiyle KARIŞTIRILMASIN)
        auto sv5 = [&](int vi, float x, float y) {
            int b = vi * 8;
            verts5[b+0]=x; verts5[b+1]=y; verts5[b+2]=0.f;
            verts5[b+3]=cr5; verts5[b+4]=cg5; verts5[b+5]=cb5;
            verts5[b+6]=0.f; verts5[b+7]=0.f;
        };
        sv5(0, mx - s5, my); sv5(1, mx + s5, my);
        sv5(2, mx, my - s5); sv5(3, mx, my + s5);
        Text7SegmentRenderer::drawTempLines(verts5, 4, 8);
    };
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_CONCENTRIC) continue;
        for (int side = 0; side < 2; ++side) {
            float mx, my;
            if (!ConstraintHitTester::constraintIconAnchor(gc, side, zoomLevel, mx, my)) continue;
            drawConcentricIcon(mx, my);
        }
    }

    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_PARALLEL && gc.type != GC_EQUAL_LENGTH) continue;
        for (int side = 0; side < 2; ++side) {
            float mx, my;
            if (!ConstraintHitTester::constraintIconAnchor(gc, side, zoomLevel, mx, my)) continue;
            auto* line = dynamic_cast<Line*>(side == 0 ? gc.shape : gc.shapeB);
            if (!line) continue;
            drawPairIcon(line, gc.type, mx, my);
        }
    }

    // ── Teğet: camgöbeği X işareti ──────────────────────────────────────────
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_TANGENT) continue;
        float tx, ty;
        if (!ConstraintHitTester::constraintIconAnchor(gc, 0, zoomLevel, tx, ty)) continue;
        drawTangentIcon(tx, ty, zoomLevel);
    }

    // ── Nokta şekil üzerinde: yeşil küçük eşkenar dörtgen ──────────────────
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_POINT_ON_SHAPE) continue;
        float px, py;
        if (!ConstraintHitTester::constraintIconAnchor(gc, 0, zoomLevel, px, py)) continue;
        drawPointOnShapeIcon(px, py, zoomLevel);
    }

    // ── Sabit Nokta: kırmızı kare (Coincident'in kırmızı karesiyle AYNI şekil,
    // "buraya kilitli" anlamı farklı bir renkle ayrışsın diye kırmızı) ──────────
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_FIXED_POINT) continue;
        float px, py;
        if (!ConstraintHitTester::constraintIconAnchor(gc, 0, zoomLevel, px, py)) continue;
        float s6 = 2.0f / zoomLevel;
        const float cr6 = 0.9f, cg6 = 0.1f, cb6 = 0.1f;
        float verts6[8 * 8]; // vertex sayısı × 8 float/vertex — auto-increment vi6 ile GARANTİ
        int vi6 = 0;
        auto sv6 = [&](float xx, float yy) {
            int b = vi6 * 8;
            verts6[b+0]=xx; verts6[b+1]=yy; verts6[b+2]=0.f;
            verts6[b+3]=cr6; verts6[b+4]=cg6; verts6[b+5]=cb6;
            verts6[b+6]=0.f; verts6[b+7]=0.f;
            vi6++;
        };
        sv6(px-s6, py-s6); sv6(px+s6, py-s6);
        sv6(px+s6, py-s6); sv6(px+s6, py+s6);
        sv6(px+s6, py+s6); sv6(px-s6, py+s6);
        sv6(px-s6, py+s6); sv6(px-s6, py-s6);
        Text7SegmentRenderer::drawTempLines(verts6, vi6, 8);
    }

    // ── Simetri: mor "◄►" — her iki noktanın üzerinde birer küçük çift ok.
    // Şekil bilerek ötekilerden ayrı: kare (Coincident/Sabit Nokta), eşkenar dörtgen
    // (Nokta-Üzerinde), X (Teğet), + (Eş Merkezli) zaten kullanımda.
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        if (gc.type != GC_SYMMETRIC) continue;
        for (int side = 0; side < 2; ++side) {
            float px, py;
            if (!ConstraintHitTester::constraintIconAnchor(gc, side, zoomLevel, px, py)) continue;
            float s7 = 3.0f / zoomLevel;
            const float cr7 = 0.65f, cg7 = 0.35f, cb7 = 0.95f;   // mor
            float verts7[8 * 8];
            int vi7 = 0;
            auto sv7 = [&](float xx, float yy) {
                int b = vi7 * 8;
                verts7[b+0]=xx; verts7[b+1]=yy; verts7[b+2]=0.f;
                verts7[b+3]=cr7; verts7[b+4]=cg7; verts7[b+5]=cb7;
                verts7[b+6]=0.f; verts7[b+7]=0.f;
                vi7++;
            };
            // Sola bakan ok (◄): tepe solda, iki kanat sağda
            sv7(px - s7, py);          sv7(px - s7 * 0.2f, py + s7 * 0.7f);
            sv7(px - s7, py);          sv7(px - s7 * 0.2f, py - s7 * 0.7f);
            // Sağa bakan ok (►)
            sv7(px + s7, py);          sv7(px + s7 * 0.2f, py + s7 * 0.7f);
            sv7(px + s7, py);          sv7(px + s7 * 0.2f, py - s7 * 0.7f);
            Text7SegmentRenderer::drawTempLines(verts7, vi7, 8);
        }
    }

    // ── Boyutsal kısıtlamalar: mavi ölçü çizgisi + değer ────────────────────
    const float dr = 0.3f, dg = 0.55f, db = 1.0f;
    // extFrom1/2: varsa, ölçü çizgisinin uçlarını ŞEKLİN gerçek uçlarına bağlayan
    // "yardımcı çizgi" (extension line, klasik teknik resim kaidesi) — ölçü etiketi
    // sürüklenip şekilden uzaklaştığında da hangi şeklin ölçüldüğü belli olsun diye.
    // labelText != nullptr ise sayı yerine O metin çizilir — pah kenarının
    // "a x φ°" etiketi için (bkz. aşağıdaki chamferDisplay bloğu).
    auto drawDimensionLine = [&](float x1, float y1, float x2, float y2, float value,
                                 bool hasExt = false,
                                 float extFrom1X = 0.f, float extFrom1Y = 0.f,
                                 float extFrom2X = 0.f, float extFrom2Y = 0.f,
                                 const char* labelText = nullptr) {
        float dx = x2 - x1, dy = y2 - y1;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-6f) return;
        float ux = dx / len, uy = dy / len;
        float nx = -uy, ny = ux;
        float tick = 3.0f / zoomLevel;

        float verts[12 * 8];
        int vi = 0;
        auto sv = [&](float x, float y) {
            int b = vi * 8;
            verts[b+0]=x; verts[b+1]=y; verts[b+2]=0.f;
            verts[b+3]=dr; verts[b+4]=dg; verts[b+5]=db; verts[b+6]=0.f; verts[b+7]=0.f;
            vi++;
        };
        sv(x1, y1); sv(x2, y2);
        sv(x1 - nx*tick, y1 - ny*tick); sv(x1 + nx*tick, y1 + ny*tick);
        sv(x2 - nx*tick, y2 - ny*tick); sv(x2 + nx*tick, y2 + ny*tick);
        if (hasExt) {
            sv(extFrom1X, extFrom1Y); sv(x1, y1);
            sv(extFrom2X, extFrom2Y); sv(x2, y2);
        }
        Text7SegmentRenderer::drawTempLines(verts, vi, 8);

        float lx, ly;   // DimensionLabelLayout ve dokunma ile AYNI merkez
        ConstraintHitTester::dimensionLabelCenter(x1, y1, x2, y2, zoomLevel, lx, ly);
        float charW = ConstraintHitTester::kCharWPx / zoomLevel, charH = ConstraintHitTester::kCharHPx / zoomLevel;
        if (labelText)
            Text7SegmentRenderer::drawString(labelText, lx, ly, charW, charH, dr, dg, db);
        else
            Text7SegmentRenderer::drawNumber(value, lx, ly, charW, charH, dr, dg, db);
    };

    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        float x1, y1, x2, y2;
        if (!ConstraintHitTester::constraintDimensionSegment(gc, zoomLevel, x1, y1, x2, y2)) continue;
        auto* extLine = (gc.type == GC_LENGTH) ? dynamic_cast<Line*>(gc.shape) : nullptr;
        // PAH ETİKETİ (2026-09-01, kullanıcı: *"5'lik bir pah istediğimde 5x45°'yi
        // kastediyorum"*). Sahnede SAKLANAN değer kenarın BOYUDUR (çözücü onu ölçebilir);
        // kullanıcıya gösterilen ise KESME MESAFESİ ve AÇI. '*' karakteri derece
        // işareti olarak çiziliyor (bkz. Text7SegmentRenderer::drawDigit).
        char chamferLabel[40];
        const char* labelText = nullptr;
        // Metin TEK KAYNAKTAN (dimensionLabelText — yerleşim ve dokunma da onu kullanıyor).
        // Eskiden burada ayrı bir "%.1fx%.0f*" vardı: 1.25'lik pah "1.3x45°" çiziliyordu ve
        // yerleşimin ölçtüğü metinle çizilen metin farklıydı (2026-11-07, L braket).
        if (gc.type == GC_LENGTH) {
            double aDist = 0.0, phiDeg = 0.0;
            if (CornerArtifacts::chamferDisplay(box, gc.shape, aDist, phiDeg) &&
                ConstraintHitTester::dimensionLabelText(box, gc, chamferLabel, sizeof(chamferLabel)))
                labelText = chamferLabel;
        }
        if (extLine) {
            drawDimensionLine(x1, y1, x2, y2, gc.value, true, extLine->x1, extLine->y1,
                              extLine->x2, extLine->y2, labelText);
        } else {
            // MESAFE ölçüleri artık sürüklenebiliyor (2026-09-01): ölçü çizgisi ölçülen
            // noktalardan uzaklaşınca hangi noktaların ölçüldüğü belirsizleşirdi —
            // GC_LENGTH'te olduğu gibi yardımcı (extension) çizgileri çiziliyor.
            // Ofset verilmemişken çizgi zaten noktaların üzerinden geçtiği için
            // yardımcı çizgiler sıfır uzunlukta olur ve görünmez.
            float dax, day, dbx, dby;
            if (ConstraintHitTester::constraintDistanceEndpoints(gc, dax, day, dbx, dby))
                drawDimensionLine(x1, y1, x2, y2, gc.value, true, dax, day, dbx, dby, labelText);
            else
                drawDimensionLine(x1, y1, x2, y2, gc.value, false, 0.f, 0.f, 0.f, 0.f, labelText);
        }
    }

    // ── Açı: mor ölçü yayı + değer ──────────────────────────────────────────
    const float anr = 0.65f, ang_ = 0.25f, anb = 1.0f;
    // Yay HER ZAMAN iki çizginin GERÇEK yönleri (fromRad..fromRad+sweepRad) arasında
    // çizilir — gerçek bir CAD programındaki gibi; sürükleme yalnızca köşeden UZAKLIĞI
    // (wedgeR) değiştirir. Çizgi(ler) bu yarıçapa yetişmiyorsa (örn. pah'lı bir köşede —
    // bkz. ChamferTool, çizgiler artık köşeye kadar uzanmıyor) çizginin YÖNÜ boyunca,
    // AYNI vertex buffer'a (dolayısıyla otomatik olarak aynı renk/kalınlıkta) bir
    // uzantı çizgisi eklenir (2026-08-24: kullanıcı "yay iki çizgi arasında ve
    // uzantısı boyunca sürüklenmeli, gerçek bir CAD uygulamasındaki gibi" dedi —
    // bir önceki "yay serbestçe döner" denemesi bunun YANLIŞ yorumuydu, geri alındı).
    auto drawAngleWedge = [&](float vx, float vy, float fromRad, float sweepRad,
                              float displayValue, float wedgeR, Line* lineA, Line* lineB) {
        // Kiriş sapması ekranda piksel altı kalsın (sabit 12 parça geniş / büyük yayda köşeli görünüyordu).
        const float step = std::sqrt(0.4f / std::max(wedgeR * zoomLevel, 1e-3f));
        const int segs = (int)std::min(256.0f, std::max(12.0f, std::ceil(std::fabs(sweepRad) / step)));
        std::vector<float> verts(segs * 2 * 8 + 4 * 8); // yay + en fazla iki uzantı segmenti
        int vi = 0;
        auto svXY = [&](float x, float y) {
            int b = vi * 8;
            verts[b+0]=x; verts[b+1]=y; verts[b+2]=0.f;
            verts[b+3]=anr; verts[b+4]=ang_; verts[b+5]=anb; verts[b+6]=0.f; verts[b+7]=0.f;
            vi++;
        };
        auto sv = [&](float ang) { svXY(vx + wedgeR * std::cos(ang), vy + wedgeR * std::sin(ang)); };
        for (int i = 0; i < segs; ++i) {
            sv(fromRad + sweepRad * (float(i) / segs));
            sv(fromRad + sweepRad * (float(i + 1) / segs));
        }
        // Çizgi yayın YARIÇAPINDAN ya KISA (dNear < wedgeR, örn. yay dışa sürüklenince)
        // ya da UZUN (dNear > wedgeR, örn. pah köşeyi kırpıp gerçek çizgiyi köşeden
        // uzaklaştırdığında — 2026-08-24'te BULUNDU: eski kod yalnızca İLK durumu ele
        // alıyordu, ikinci — asıl pah senaryosunda olan — durumda uzantı hiç ÇİZİLMİYOR,
        // yay çizgilerin hiç ulaşmadığı boş bir alanda "asılı" kalıyordu) olabilir —
        // HER İKİ durumda da yayı gerçek çizgiye bağlayan bir uzantı çizgisi gerekir.
        auto extendIfNeeded = [&](Line* line, float ang) {
            if (!line) return; // eksen tarafı (Line değil) zaten sonsuz sayılır
            float dNear = std::min(std::hypot(line->x1 - vx, line->y1 - vy),
                                   std::hypot(line->x2 - vx, line->y2 - vy));
            if (std::fabs(dNear - wedgeR) < 1e-4f) return; // zaten çakışık, çizecek bir şey yok
            svXY(vx + dNear  * std::cos(ang), vy + dNear  * std::sin(ang));
            svXY(vx + wedgeR * std::cos(ang), vy + wedgeR * std::sin(ang));
        };
        extendIfNeeded(lineA, fromRad);
        extendIfNeeded(lineB, fromRad + sweepRad);
        Text7SegmentRenderer::drawTempLines(verts.data(), vi, 8);

        float lx, ly;
        ConstraintHitTester::angleLabelCenter(vx, vy, fromRad, sweepRad, wedgeR, zoomLevel, lx, ly);
        float charW = ConstraintHitTester::kCharWPx / zoomLevel, charH = ConstraintHitTester::kCharHPx / zoomLevel;
        Text7SegmentRenderer::drawNumber(displayValue, lx, ly, charW, charH, anr, ang_, anb);
    };
    for (const auto& gc : box->geometricConstraints) {
        if (constraint_view::isHidden(gc)) continue;   // Kısıtlama Listesi panelinden gizlendi (yalnızca GÖRSEL)
        if (refersToHidden(gc)) continue;   // gizli yardımcı geometriye ait
        // Pahın KENDİ açı kısıtı AYRI bir ölçü olarak gösterilmez: pahın tek etiketi
        // yukarıdaki "a x φ°"dir, açı zaten onun sağ yarısıdır. Ayrıca çizilseydi
        // köşede iki üst üste binen ölçü olurdu.
        if (ConstraintHitTester::isChamferOwnAngle(gc)) continue;
        float vx, vy, fromRad, sweepRad;
        if (!ConstraintHitTester::constraintAngleWedge(gc, vx, vy, fromRad, sweepRad)) continue;
        float displayValue = ConstraintHitTester::angleDisplayValueDeg(gc);
        Line* lineA = dynamic_cast<Line*>(gc.shape);
        Line* lineB = dynamic_cast<Line*>(gc.shapeB);
        drawAngleWedge(vx, vy, fromRad, sweepRad, displayValue,
                       ConstraintHitTester::angleWedgeRadius(gc, zoomLevel), lineA, lineB);
    }
}

void ConstraintRenderer::drawCoincidentIcon(float mx, float my, float zoomLevel) {
    // Coincident: kırmızı kare
    const float half = 1.5f / zoomLevel;
    float verts[] = {
        mx-half, my-half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
        mx+half, my-half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
        mx+half, my-half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
        mx+half, my+half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
        mx+half, my+half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
        mx-half, my+half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
        mx-half, my+half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
        mx-half, my-half, 0.f,  1.f,0.2f,0.2f,  0.f,0.f,
    };
    Text7SegmentRenderer::drawTempLines(verts, 8, 8);
}

void ConstraintRenderer::drawHVIcon(bool horizontal, float cx, float cy, float zoomLevel) {
    // Yatay / Dikey: turuncu bracket ikonu
    const float s = 3.5f / zoomLevel;
    const float t = 2.0f / zoomLevel;
    const float cr = 1.0f, cg = 0.55f, cb = 0.0f;
    float verts[48];
    auto setVert = [&](int vi, float x, float y) {
        int base = vi * 8;
        verts[base+0] = x;  verts[base+1] = y;  verts[base+2] = 0.f;
        verts[base+3] = cr; verts[base+4] = cg;  verts[base+5] = cb;
        verts[base+6] = 0.f; verts[base+7] = 0.f;
    };
    if (horizontal) {
        setVert(0, cx - s, cy); setVert(1, cx + s, cy);
        setVert(2, cx - s, cy - t); setVert(3, cx - s, cy + t);
        setVert(4, cx + s, cy - t); setVert(5, cx + s, cy + t);
    } else {
        setVert(0, cx, cy - s); setVert(1, cx, cy + s);
        setVert(2, cx - t, cy + s); setVert(3, cx + t, cy + s);
        setVert(4, cx - t, cy - s); setVert(5, cx + t, cy - s);
    }
    Text7SegmentRenderer::drawTempLines(verts, 6, 8);
}

void ConstraintRenderer::drawTangentIcon(float tx, float ty, float zoomLevel) {
    // Teğet: camgöbeği X işareti
    const float s3 = 3.0f / zoomLevel;
    const float cr3 = 0.0f, cg3 = 0.85f, cb3 = 0.85f;
    float verts3[32]; // 4 vertex * 8 float/vertex
    auto sv3 = [&](int vi, float x, float y) {
        int b = vi * 8;
        verts3[b+0]=x; verts3[b+1]=y; verts3[b+2]=0.f;
        verts3[b+3]=cr3; verts3[b+4]=cg3; verts3[b+5]=cb3;
        verts3[b+6]=0.f; verts3[b+7]=0.f;
    };
    sv3(0, tx - s3, ty - s3); sv3(1, tx + s3, ty + s3);
    sv3(2, tx - s3, ty + s3); sv3(3, tx + s3, ty - s3);
    Text7SegmentRenderer::drawTempLines(verts3, 4, 8);
}

void ConstraintRenderer::drawPointOnShapeIcon(float px, float py, float zoomLevel) {
    // Nokta şekil üzerinde: yeşil küçük eşkenar dörtgen
    const float s4 = 2.5f / zoomLevel;
    const float cr4 = 0.2f, cg4 = 0.9f, cb4 = 0.3f;
    float verts4[8 * 8];
    int vi4 = 0;
    auto sv4 = [&](float xx, float yy) {
        int b = vi4 * 8;
        verts4[b+0]=xx; verts4[b+1]=yy; verts4[b+2]=0.f;
        verts4[b+3]=cr4; verts4[b+4]=cg4; verts4[b+5]=cb4;
        verts4[b+6]=0.f; verts4[b+7]=0.f;
        vi4++;
    };
    sv4(px, py + s4); sv4(px + s4, py);
    sv4(px + s4, py); sv4(px, py - s4);
    sv4(px, py - s4); sv4(px - s4, py);
    sv4(px - s4, py); sv4(px, py + s4);
    Text7SegmentRenderer::drawTempLines(verts4, vi4, 8);
}
