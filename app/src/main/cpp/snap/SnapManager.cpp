#include "SnapManager.h"
#include <cmath>

SnapManager::SnapResult SnapManager::apply(
    double worldX, double worldY,
    const std::vector<std::pair<double,double>>& grips,
    bool hasOrigin, double originX, double originY,
    double zoomLevel, const std::vector<SnapCurve>* curves, bool allowTangent) const
{
    SnapResult r = applyImpl(worldX, worldY, grips, hasOrigin, originX, originY, zoomLevel, curves, allowTangent);
    r.kind = r.type;
    return r;
}

SnapManager::SnapResult SnapManager::applyImpl(
    double worldX, double worldY,
    const std::vector<std::pair<double,double>>& grips,
    bool hasOrigin, double originX, double originY,
    double zoomLevel, const std::vector<SnapCurve>* curves, bool allowTangent) const
{
    if (!curves) curves = activeCurves;
    allowTangent = allowTangent || activeAllowTangent;
    // Her dal KENDİ bayrağına bakıyor (`enabled` ARTIK ortak bir dış kapı DEĞİL) —
    // Grid'te bulunan hatanın (2026-08-26: "Izgara" butonu ayrı "Snap" master'ına
    // dokunmadığından hiç çalışmıyordu) AYNI sınıfını Ortho'da baştan önlemek için
    // bilinçli tercih: `enabled` sadece point/angle'ın (asıl "Snap" butonunun
    // kapsamındaki ikisi) kendi koşuluna eklenmiş bir ek şart, ayrı bir sarmalayıcı
    // blok değil.

    // 1. Point snap — en yüksek öncelik ("Snap" butonuna bağlı)
    if (enabled && pointSnap && !grips.empty()) {
        double snapRadius = 10.0 / zoomLevel;
        double nearestDist = snapRadius;
        double nx = worldX, ny = worldY;
        int idx = -1;

        for (size_t i = 0; i < grips.size(); ++i) {
            const auto& g = grips[i];
            double dx = worldX - g.first;
            double dy = worldY - g.second;
            double dist = std::sqrt(dx * dx + dy * dy);
            if (dist < nearestDist) {
                nearestDist = dist;
                nx = g.first;
                ny = g.second;
                idx = (int)i;
            }
        }
        if (idx >= 0) { SnapResult r{nx, ny, SNAP_POINT}; r.gripIndex = idx; return r; }
    }

    // 1b. TEĞET NOKTASI (2026-11-17, snap 2. aşama): çizginin başlangıcından (origin) bir çembere / yaya çizilen teğetin
    //     değme noktası parmağa yakınsa oraya. Yalnız çizgi araçları (allowTangent), "Snap" anahtarına bağlı.
    // 1c. GÖVDE / EKSEN: parmağa en yakın gövde noktası (doğru parçasının İÇİ, çember, yay) ya da X / Y ekseni. Uçlar
    //     (1.) ve orijin zaten uç hedefi. Açı / ortho'dan ÖNCE: niyet daha belirgin (o eğriye bağlanmak).
    if (enabled && pointSnap) {
        const double snapRadius = 10.0 / zoomLevel;
        auto angIn = [](double ang, double st, double sw) {   // ang yay süpürmesinin içinde mi (CCW, sw > 0 varsayılmaz)
            const double twoPi = 2.0 * M_PI;
            double d = std::fmod(ang - st, twoPi); if (d < 0) d += twoPi;
            if (sw >= 0) return d <= sw + 1e-12;
            double e = std::fmod(st - ang, twoPi); if (e < 0) e += twoPi; return e <= -sw + 1e-12;
        };
        // ORTHO AÇIKKEN (kullanıcının seçtiği kip) gövde / eksen yakalaması yatay / düşey doğrunun o eğriyle KESİŞİMİNE
        // yapışır: çizgi hem yatay / düşey kalır hem eğriye bağlanır (iki kısıt). Teğet ortho'yla bağdaşmaz, denenmez.
        const bool orthoActive = orthoMode && hasOrigin && std::hypot(worldX - originX, worldY - originY) > 0.001;
        if (orthoActive) {
            const bool horiz = std::fabs(worldX - originX) >= std::fabs(worldY - originY);
            // Ortho noktası (TAM): yatayda y = oy, düşeyde x = ox.
            const double qx = horiz ? worldX : originX, qy = horiz ? originY : worldY;
            double best = snapRadius; SnapResult br{qx, qy, SNAP_NONE};
            auto consider = [&](double px, double py, SnapType t, int ci, int axisId) {
                // kesişim parmağın tarafında olmalı (başlangıcın gerisinde değil)
                if (horiz ? ((px - originX) * (worldX - originX) <= 0) : ((py - originY) * (worldY - originY) <= 0)) return;
                const double dd = std::hypot(px - qx, py - qy);
                if (dd < best) { best = dd; br = {px, py, t}; br.curveIndex = ci; br.axis = axisId; }
            };
            if (curves) for (size_t i = 0; i < curves->size(); ++i) {
                const SnapCurve& c = (*curves)[i];
                if (c.kind == 0) {
                    const double vx = c.c - c.a, vy = c.d - c.b;
                    const double den = horiz ? vy : vx;
                    if (std::fabs(den) < 1e-12) continue;
                    const double t = horiz ? (originY - c.b) / vy : (originX - c.a) / vx;
                    if (t <= 0.0 || t >= 1.0) continue;
                    if (horiz) consider(c.a + t * vx, originY, SNAP_BODY, (int)i, 0);
                    else       consider(originX, c.b + t * vy, SNAP_BODY, (int)i, 0);
                } else {
                    const double off = horiz ? (originY - c.b) : (originX - c.a);
                    const double h2 = c.c * c.c - off * off;
                    if (h2 < 0) continue;
                    const double h = std::sqrt(h2);
                    for (int sg = -1; sg <= 1; sg += 2) {
                        const double px = horiz ? c.a + sg * h : originX, py = horiz ? originY : c.b + sg * h;
                        if (c.kind == 2 && !angIn(std::atan2(py - c.b, px - c.a), c.d, c.e)) continue;
                        consider(px, py, SNAP_BODY, (int)i, 0);
                    }
                }
            }
            if (horiz) consider(0.0, originY, SNAP_AXIS, -1, 2);   // yatay doğru × Y ekseni
            else       consider(originX, 0.0, SNAP_AXIS, -1, 1);   // düşey doğru × X ekseni
            if (br.type != SNAP_NONE) { br.ortho = true; br.ox = originX; br.oy = originY; return br; }
        }
        if (allowTangent && hasOrigin && curves && !orthoActive) {
            double best = snapRadius; SnapResult br{worldX, worldY, SNAP_NONE};
            for (size_t i = 0; i < curves->size(); ++i) {
                const SnapCurve& c = (*curves)[i];
                if (c.kind != 1 && c.kind != 2) continue;
                const double dx = originX - c.a, dy = originY - c.b, D = std::hypot(dx, dy), r = c.c;
                if (D <= r * (1 + 1e-9)) continue;                 // başlangıç çemberin içinde / üstünde: teğet yok
                const double base = std::atan2(dy, dx), al = std::acos(r / D);
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    const double ang = base + sgn * al;
                    if (c.kind == 2 && !angIn(ang, c.d, c.e)) continue;
                    const double tx = c.a + r * std::cos(ang), ty = c.b + r * std::sin(ang);
                    const double dist = std::hypot(worldX - tx, worldY - ty);
                    if (dist < best) { best = dist; br = {tx, ty, SNAP_TANGENT}; br.curveIndex = (int)i; }
                }
            }
            if (br.type != SNAP_NONE) return br;
        }
        double best = snapRadius; SnapResult br{worldX, worldY, SNAP_NONE};
        // EŞİTLİK PAYI (2026-12-04, metamorfik tohum 100/129): Döndür kopyasıyla eksene düşen çizgi x = ±1e-14'te kalıyor;
        // gövde ile eksen uzaklığı bu kırıntıyla ayrışıp aynada öbür adayı seçtiriyordu (A eksene, B çizgiye bağlandı).
        // Yeni aday ancak payı aşan farkla daha yakınsa yerini alır → tam eşitlikteki eski sıra (gövde önce, listede ilk) korunur.
        const double tie = 1e-9 * std::max(1.0, std::fabs(worldX) + std::fabs(worldY));
        if (!orthoActive && curves) for (size_t i = 0; i < curves->size(); ++i) {
            const SnapCurve& c = (*curves)[i];
            double px, py;
            if (c.kind == 0) {
                const double vx = c.c - c.a, vy = c.d - c.b, L2 = vx * vx + vy * vy;
                if (L2 < 1e-18) continue;
                const double t = ((worldX - c.a) * vx + (worldY - c.b) * vy) / L2;
                if (t <= 0.0 || t >= 1.0) continue;                // parçanın dışı: uçları uç yakalama karşılar
                px = c.a + t * vx; py = c.b + t * vy;
            } else {
                const double dx = worldX - c.a, dy = worldY - c.b, d = std::hypot(dx, dy);
                if (d < 1e-12) continue;
                const double ang = std::atan2(dy, dx);
                if (c.kind == 2 && !angIn(ang, c.d, c.e)) continue;
                px = c.a + c.c * dx / d; py = c.b + c.c * dy / d;
            }
            const double dist = std::hypot(worldX - px, worldY - py);
            if (dist < best - tie) { best = dist; br = {px, py, SNAP_BODY}; br.curveIndex = (int)i; }
        }
        if (!orthoActive && std::fabs(worldY) < best - tie) { best = std::fabs(worldY); br = {worldX, 0.0, SNAP_AXIS}; br.axis = 1; }
        if (!orthoActive && std::fabs(worldX) < best - tie) { best = std::fabs(worldX); br = {0.0, worldY, SNAP_AXIS}; br.axis = 2; }
        if (br.type != SNAP_NONE) return br;
    }

    // 2. Ortho — yatay/dikey kilit (90° adım), KENDİ bağımsız bayrağıyla (Grid gibi
    // "Snap" master'ından bağımsız). Açıkken 3. adımdaki 45° açı snap'i hiç devreye
    // girmez (burası zaten dönüş yapar) — kullanıcı Ortho'yu açtıysa 45°'lik ara
    // açılara değil sadece yatay/dikeye kilitlenmek istiyor demektir.
    if (orthoMode && hasOrigin) {
        double dx = worldX - originX;
        double dy = worldY - originY;
        double dist = std::sqrt(dx * dx + dy * dy);
        if (dist > 0.001) {
            constexpr double STEP = M_PI / 2.0; // 90°
            double angle = std::atan2(dy, dx);
            double snappedAngle = std::round(angle / STEP) * STEP;
            // Tam yatay / düşey: kayan nokta cos(π/2) = 6e-17 artığı bırakmasın (otomatik Yatay / Dikey TAM eşitliğe bakar).
            const long q = std::lround(snappedAngle / STEP);
            const double ex = (q % 2 == 0) ? ((q / 2) % 2 == 0 ? dist : -dist) : 0.0;
            const double ey = (q % 2 != 0) ? (((q - 1) / 2) % 2 == 0 ? dist : -dist) : 0.0;
            (void)snappedAngle;
            SnapResult r{originX + ex, originY + ey, SNAP_ORTHO};
            r.ortho = true; r.ox = originX; r.oy = originY;
            return r;
        }
    }

    // 3. Angle snap — referans noktaya göre 45° adımlar ("Snap" butonuna bağlı)
    if (enabled && angleSnap && hasOrigin) {
        double dx = worldX - originX;
        double dy = worldY - originY;
        double dist = std::sqrt(dx * dx + dy * dy);
        if (dist > 0.001) {
            constexpr double STEP = M_PI / 4.0; // 45°
            // TOLERANS (2026-11-18, kullanıcı kararı "açı adımı yalnız yakınken devreye girsin"): eskiden HER yön en yakın
            // 45° katına yuvarlanıyordu — Snap açıkken keyfi açılı çizgi çizilemiyordu (53. çizimde Peaucellier kolları
            // bu yüzden Yatay / Dikey kısıtı aldı). Artık yalnız 45° katının ±kAngleSnapTolDeg derecesi içindeyse yakalar;
            // dışında yerleştirme SERBEST (ızgara snap'ine düşer). 0° / 90° katlarında Yatay / Dikey kısıtı aynen kalır.
            constexpr double kAngleSnapTolDeg = 5.0;
            double angle = std::atan2(dy, dx);
            double snappedAngle = std::round(angle / STEP) * STEP;
            if (std::fabs(angle - snappedAngle) <= kAngleSnapTolDeg * M_PI / 180.0) {
            const long q = std::lround(angle / STEP);
            SnapResult r{originX + std::cos(snappedAngle) * dist, originY + std::sin(snappedAngle) * dist, SNAP_ANGLE};
            // 0° / 90° / 180° / 270° (kullanıcı kararı 2026-11-17): TAM yatay / düşey + otomatik Yatay / Dikey.
            if (q % 2 == 0) {
                const long h = q / 2;   // 90° adımı
                const long m = ((h % 4) + 4) % 4;
                r.x = originX + (m == 0 ? dist : m == 2 ? -dist : 0.0);
                r.y = originY + (m == 1 ? dist : m == 3 ? -dist : 0.0);
                r.ortho = true; r.ox = originX; r.oy = originY;
            }
            return r;
            }   // tolerans içi
        }
    }

    // 4. Grid snap — en düşük öncelik, kendi bağımsız bayrağıyla (mevcut geometriye/
    // açıya/ortho'ya öncelik tanınır, hiçbiri uygulanamadığında dünyayı ızgaraya yuvarlar)
    if (gridSnap) {
        double spacing = computeGridSpacing(zoomLevel);
        if (spacing > 0.0f) {
            return {
                std::round(worldX / spacing) * spacing,
                std::round(worldY / spacing) * spacing,
                SNAP_GRID
            };
        }
    }

    return {worldX, worldY, SNAP_NONE};
}

double SnapManager::computeGridSpacing(double zoomLevel) {
    if (zoomLevel < 1e-6) zoomLevel = 1e-6;
    // zoom=1'de ~20 dünya birimlik aralık hedeflenir (ekranda makul sayıda
    // çizgi); zoomLevel arttıkça (yakınlaşınca) aralık küçülür, azaldıkça büyür —
    // sonuç ekranda kabaca sabit piksel aralığı olarak algılanır (bkz. snapRadius'un
    // 10.0/zoomLevel kullanan aynı kalıbı).
    constexpr double kTargetSpacingAtZoom1 = 20.0;
    double raw = kTargetSpacingAtZoom1 / zoomLevel;

    // "Güzel" (1-2-5 × 10^n) bir değere yuvarla.
    double mag = std::pow(10.0, std::floor(std::log10(raw)));
    double norm = raw / mag;
    double nice;
    if (norm < 1.5)      nice = 1.0;
    else if (norm < 3.5) nice = 2.0;
    else if (norm < 7.5) nice = 5.0;
    else                  nice = 10.0;
    return nice * mag;
}
