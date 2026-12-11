// DxfExporter — DXF DIŞA AKTARMA (2026-11-27; yol haritası Faz 4 "CAD birlikte çalışabilirliği için en kritik format").
//
// Kararlar (kullanıcıya raporlandı, değiştirilebilir):
//   - Sürüm R12 ASCII (AC1009): CAM yazılımlarında en geniş uyum; HEADER + ENTITIES yeterli.
//   - Varlıklar: LINE, ARC, CIRCLE, POINT (kullanıcının çizdiği; kesişimden türetilen noktalar hariç). Elips R12'de yok →
//     kapalı POLYLINE, kiriş hatası ≤ kEllipseChordTol (CNC hedefinin yarısı).
//   - YARDIMCI (isConstruction) geometri ve ölçü etiketleri yazılmaz (gerçek profil = işlenecek geometri).
//   - Sayılar %.17g: double bit bit geri okunur (CNC: yuvarlama = veri kaybı). Birim mm ($INSUNITS R12'de yok → $MEASUREMENT 1).
//   - Yaylar uygulamada her zaman CCW; DXF ARC da CCW (başlangıç → bitiş açısı, derece).
#pragma once
#include <string>

class ShapeBox;

namespace DxfExporter {
    constexpr double kEllipseChordTol = 5e-4;
    std::string toDxf(const ShapeBox* box);
}
