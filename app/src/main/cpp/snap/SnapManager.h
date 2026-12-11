#ifndef SIMPLE_SKETCH_SNAPMANAGER_H
#define SIMPLE_SKETCH_SNAPMANAGER_H

#include <vector>
#include <utility>

class SnapManager {
public:
    bool enabled    = false;
    bool pointSnap  = true;
    bool angleSnap  = true;
    bool gridSnap   = false;
    bool orthoMode  = false;

    enum SnapType { SNAP_NONE, SNAP_POINT, SNAP_ANGLE, SNAP_GRID, SNAP_ORTHO, SNAP_AXIS, SNAP_BODY, SNAP_TANGENT };

    // Gövde / teğet yakalama hedefi (2026-11-17, snap 2. aşama). kind 0: doğru PARÇASI (a,b)-(c,d); 1: çember merkez (a,b)
    // yarıçap c; 2: yay = çember + başlangıç açısı d, süpürme e (radyan, CCW). Şekil kimliği çağıranda (aynı sıra).
    struct SnapCurve { int kind; double a, b, c, d, e; };

    // Gövde / teğet hedefleri: DrawingManager jest başında ayarlar (araçlar apply'ı eski imzayla çağırır). apply'a açıkça
    // verilen curves / allowTangent bunlardan önceliklidir.
    const std::vector<SnapCurve>* activeCurves = nullptr;
    bool activeAllowTangent = false;

    struct SnapResult {
        double x, y;
        SnapType type = SNAP_NONE;
        // Snap'le otomatik kısıt (2026-11-17): SNAP_POINT'te hedefin grips içindeki sırası; SNAP_ORTHO'da referans nokta.
        // Araçlar parmak kalkınca göstergeyi gizlemek için yalnız `type`ı NONE yapar; bu alanlar kalır (DrawingManager okur).
        int gripIndex = -1;
        bool ortho = false;      // sonuç TAM yatay / düşey (ortho ya da açı adımı 0° / 90°) → otomatik Yatay / Dikey
        double ox = 0.0, oy = 0.0;
        int curveIndex = -1;     // SNAP_BODY / SNAP_TANGENT: curves içindeki sıra
        int axis = 0;            // SNAP_AXIS: 1 = X ekseni, 2 = Y ekseni
        SnapType kind = SNAP_NONE;   // apply'ın verdiği tür — araçlar `type`ı sıfırlasa da kalır
    };

    // grips    : getAllGripPositions() çıktısı (point snap hedefleri)
    // hasOrigin: açı snap için referans noktası var mı
    // originX/Y: açı snap referans noktası (çizgi başı, yay merkezi vb.)
    // zoomLevel: pixel-to-world tolerans dönüşümü için
    SnapResult applyImpl(
        double worldX, double worldY,
        const std::vector<std::pair<double,double>>& grips,
        bool hasOrigin, double originX, double originY,
        double zoomLevel, const std::vector<SnapCurve>* curves, bool allowTangent) const;
    SnapResult apply(
        double worldX, double worldY,
        const std::vector<std::pair<double,double>>& grips,
        bool hasOrigin, double originX, double originY,
        double zoomLevel,
        const std::vector<SnapCurve>* curves = nullptr,   // gövde / teğet hedefleri (yoksa yalnız eksenler)
        bool allowTangent = false                         // teğet noktası yakalama (çizgi araçları, hasOrigin)
    ) const;

    void setEnabled(bool e)            { enabled   = e; }
    void setPointSnap(bool e)          { pointSnap = e; }
    void setAngleSnap(bool e)          { angleSnap = e; }
    void setGridSnap(bool e)           { gridSnap  = e; }
    // Grid gibi "Snap" master anahtarından (enabled) BAĞIMSIZ — kullanıcı sadece
    // Ortho'yu açıp Snap'e hiç dokunmamış olabilir (bkz. apply()'daki kapsamlı not).
    void setOrthoMode(bool e)          { orthoMode = e; }

    // Izgara aralığını dünya biriminde hesaplar: ekranda yaklaşık sabit piksel
    // aralığı (1-2-5 dizisi) kalacak şekilde zoomLevel'a göre uyarlanır — hem
    // grid çizimi (AxisAndGridRenderer) HEM grid snap AYNI fonksiyonu kullanır,
    // böylece snap noktaları her zaman çizilen ızgara kesişimleriyle örtüşür.
    static double computeGridSpacing(double zoomLevel);
};

#endif
