//
// Created by sumercan on 26.01.2026.
//

#include "Arc.h"
#include "Point.h"
#include "Utils.h"
#include <cmath>
#include <vector>


bool isAngleInArc(double target, double start, double sweep) {
    // 1. Açıları 0-360 arasına sabitleyen yardımcı fonksiyon
    auto wrap360 = [](double a) {
        double res = fmod(a, 360.0);
        if (res < 0) res += 360.0;
        return res;
    };

    // 2. Başlangıç ve hedefi 0-360 bandına al
    double s = wrap360(start);
    double t = wrap360(target);

    // 3. Hedefin başlangıca göre olan "saat yönünün tersi" mesafesini bul
    double relative = t - s;
    if (relative < 0) relative += 360.0;

    // 4. Bu mesafe süpürme açısı içinde mi?
    // (Sweep pozitifse CCW, negatifse CW kontrolü)
    if (sweep >= 0) {
        return relative <= sweep;
    } else {
        return (360.0 - relative) <= std::fabs(sweep);
    }
}

// Constructor
Basic_Arc::Basic_Arc(double cx, double cy, double sx, double sy, double ex, double ey,
         float thickness, float r, float g, float b){
    this->centerX = cx;
    this->centerY = cy;
    this->startX = sx;
    this->startY = sy;
    this->endX = ex;
    this->endY = ey;
    this->thickness = thickness;
    this->maxSegments = 90;
    this->activeSegments = 10;
    this->r = r;
    this->g = g;
    this->b = b;
    this->radius = 0.0;
    this->startAngle = 0.0;
    this->endAngle = 0.0;
    this->sweepAngle = 0.0;
    this->isFullCircle = false;
    this->isSelected = false;
    this->VAO=0; this->VBO=0;

    this->shape_type = ShapeType::BODY_ARC;

    // Geometry computation (no GL calls — safe outside GL thread)
    double dx = sx - cx;
    double dy = sy - cy;
    this->radius = sqrt(dx * dx + dy * dy);
    this->startAngle = atan2(sy - cy, sx - cx);
    this->endAngle   = atan2(ey - cy, ex - cx);
    if (this->sweepAngle == 0.0) {
        this->sweepAngle = this->endAngle - this->startAngle;
        if (this->sweepAngle <= 0) this->sweepAngle += 2.0 * M_PI;
    }
    this->isFullCircle = (this->sweepAngle < 0.001f || this->sweepAngle > 6.28f);
    this->startX = cx + this->radius * cos(this->startAngle);
    this->startY = cy + this->radius * sin(this->startAngle);
    this->endX   = cx + this->radius * cos(this->endAngle);
    this->endY   = cy + this->radius * sin(this->endAngle);
}

// GPU verilerini hazırla ve GPU'ya gönder
void Basic_Arc::initGPU() {
    releaseGPU();   // önceki VAO / VBO (bu bağlamınsa) silinir — bkz. BasicShape::releaseGPU

    double dx = startX - centerX;
    double dy = startY - centerY;
    this->radius = sqrt(dx * dx + dy * dy);
    this->startAngle = atan2(startY - centerY, startX - centerX);
    this->endAngle = atan2(endY - centerY, endX - centerX);

    // sweepAngle'ı sadece 0 ise hesapla, zaten set edilmişse dokunma!
    if (this->sweepAngle == 0.0) {
        this->sweepAngle = endAngle - startAngle;
        if (sweepAngle <= 0) sweepAngle += 2.0 * M_PI;
    }

    this->isFullCircle = (sweepAngle < 0.001f || sweepAngle > 6.28f);

    this->startX = centerX + radius * cos(startAngle);
    this->startY = centerY + radius * sin(startAngle);
    this->endX = centerX + radius * cos(endAngle);
    this->endY = centerY + radius * sin(endAngle);

    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    stampGPU();
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    int maxByteSize = (maxSegments + 1) * 2 * 8 * (int)sizeof(float);
    glBufferData(GL_ARRAY_BUFFER, maxByteSize, nullptr, GL_DYNAMIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glBindVertexArray(0);

    updateGeometry(centerX, centerY, radius, startAngle, sweepAngle);
}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Basic_Arc::setupGPU() {
    this->initGPU();
}

// GPU kaynaklarını temizle
void Basic_Arc::clearGPU() {
    releaseGPU();
}

// Şekli çiz
void Basic_Arc::draw(GLuint shaderID) {
    int countToDraw = (activeSegments + 1) * 2;
    // En az 4 vertex (1 segment) olmadan çizim yapma
    if (countToDraw < 4) return;

    glUniform1i(glGetUniformLocation(shaderID, "uIsSelected"), isSelected);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstrained"), parent && parent->isFullyConstrained);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstruction"), parent && parent->isConstruction);
    glBindVertexArray(this->VAO);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, (activeSegments + 1) * 2);
    glBindVertexArray(0);
}

SelectionResult Basic_Arc::hitTest(float worldX, float worldY, float tolerance){
    SelectionResult result;

    // Gövde (Body) Kontrolü
    double dx = worldX - centerX;
    double dy = worldY - centerY;
    double dist = sqrt(dx * dx + dy * dy);

    if (dist < (radius - tolerance) || dist > (radius + tolerance)) {
        return result; // Mesafe dışıysa hemen çık
    }

    // 1. Radyal mesafe kontrolü (Çizginin kalınlığı kadar tolerans)
    if (dist - radius <= tolerance) {

        // 2. Dokunulan noktanın merkezden açısını hesapla (Derece cinsinden)
        double clickAngleDeg = atan2(dy, dx) * 180.0 / M_PI;
        if (clickAngleDeg < 0) clickAngleDeg += 360.0; // Negatif açıları (alt yarı düzlem) pozitife çevir

        if (sweepAngle <= 0) sweepAngle += 2.0 * M_PI;

        // 2. Radyan olan parametreleri dereceye çevir
        double startDeg = startAngle * 180.0 / M_PI;
        double sweepDeg = sweepAngle * 180.0 / M_PI;


        // 3. Yayın içinde mi bak
        if (isAngleInArc(clickAngleDeg, startDeg, sweepDeg)) {
            result.bShape = this;
            result.part = ShapeType::BODY_ARC;
            return result;
        }
    }
    return result;
}

void Basic_Arc::updateGeometry(double cx, double cy, double _r, double sa, double sw) {
    this->centerX = cx; this->centerY = cy;
    this->radius = _r; this->startAngle = sa; this->sweepAngle = sw;

    // 1. Açıya göre kaç segment kullanılacağını hesapla (Maksimum 90)
    // 360 derece (2PI) için 90 segment ise, oranlama yapıyoruz:
    double ratio = std::fabs(sweepAngle) / (2.0 * M_PI);
    this->activeSegments = (int)((double) maxSegments * ratio);
    if (activeSegments < 10) activeSegments = 10; // Çok küçük yaylarda bile minimum kalite
    if (activeSegments > maxSegments) activeSegments = maxSegments;

    std::vector<float> vertices;
    double angleStep = sweepAngle / (double) activeSegments;

    for (int i = 0; i <= activeSegments; i++) {
        double angle = startAngle + (double)i * angleStep;
        float cosA = (float)cos(angle);
        float sinA = (float)sin(angle);

        float vx = (float)(centerX + radius * cos(angle));
        float vy = (float)(centerY + radius * sin(angle));

        // Shader kalınlığı normal ile yaptığı için koordinatlar aynı kalıyor
        // Vertex 1 (Üst)
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, cosA, sinA});
        // Vertex 2 (Alt)
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, -cosA, -sinA});
    }

    int maxByteSize =(maxSegments + 1) * 2 * 8 * (int) sizeof(float);
    if (vertices.size() * sizeof(float) > maxByteSize) {
        LOGE("HATA: Yay verisi ayrılan bellekten büyük! Segments: %d", activeSegments);
        return;
    }

    // 2. Sadece oluşturduğumuz veriyi buffer'ın başına yaz
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (int) vertices.size() * (int) sizeof(float), vertices.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}



// Constructor
Arc::Arc(double cx, double cy, double sx, double sy, double ex, double ey,
         float thickness, float r, float g, float b){
    this->centerX = cx;
    this->centerY = cy;
    this->startX = sx;
    this->startY = sy;
    this->endX = ex;
    this->endY = ey;
    this->thickness = thickness;
    this->r = r;
    this->g = g;
    this->b = b;
    this->isFullCircle = false;
    // Tam daire durumunda new'lenmeyebilir; çöp pointer önlemek için nullptr ile başlat
    this->startPoint = nullptr;
    this->endPoint   = nullptr;
    this->centerPoint = nullptr;

    this->body = new Basic_Arc(this->centerX, this->centerY, this->startX, this->startY,
                               this->endX, this->endY, this->thickness,
                               this->r, this->g, this->b);
    this->body->shape_type = ShapeType::BODY_ARC;
    this->body->parent = this;
    this->startAngle = body->getStartAngle();
    this->endAngle = body->getEndAngle();
    this->sweepAngle = body->getSweepAngle();
    this->radius = body->getRadius();
    // Uçlar ÇEMBER ÜZERİNE izdüşürülmüş değerlerdir (Basic_Arc yarıçapı başlangıçtan alır, bitişi açısıyla
    // çembere taşır). Ham parmak/snap noktası burada kalıyordu ve DOSYAYA o yazılıyordu: gerçek uçtan 1.15 birime
    // kadar sapma, yalnız yeniden yüklemede düzeliyordu (2026-11-25, rastgele senaryo üreteci; docs/history/h6).
    // Zaten çember üzerindeki uç (yüklenen dosya, çözücü çıktısı) OLDUĞU GİBİ kalır: cos(atan2(…)) gidiş-dönüşü ~1e-15
    // oynatır ve kaydet→yükle→kaydet bit bit eşitliğini bozardı (test_save_load_roundtrip_angle).
    const double onTol = 1e-9 * std::max(1.0, this->radius);
    if (std::fabs(std::hypot(this->endX - cx, this->endY - cy) - this->radius) > onTol) {
        this->endX = body->getEndX();
        this->endY = body->getEndY();
    }
    if (std::fabs(std::hypot(this->startX - cx, this->startY - cy) - this->radius) > onTol) {
        this->startX = body->getStartX();
        this->startY = body->getStartY();
    }

    // arc'a ait noktalar hesaplamalar sırasında değişmiş olabilir;
    // o yüzden body'i oluşturduktan sonra nokta konumlarını al!
    this->centerPoint = new Basic_Point(body->getCenterX(), body->getCenterY(),
                                        this->r, this->g, this->b,this->thickness);
    this->centerPoint->shape_type = ShapeType::CENTER_POINT_ARC;
    this->centerPoint->parent = this;

    if(!body->is_fullCircle()){ // arc tam bir çember değilse başlangıç ve bitiş noktalarını oluştur!
        this->startPoint = new Basic_Point(body->getStartX(), body->getStartY(),
                                           this->r, this->g, this->b,this->thickness);
        this->startPoint->shape_type = ShapeType::START_POINT;
        this->startPoint->parent = this;

        this->endPoint = new Basic_Point(body->getEndX(), body->getEndY(),
                                         this->r, this->g, this->b,this->thickness);
        this->endPoint->shape_type = ShapeType::END_POINT;
        this->endPoint->parent = this;
    }
}

Arc::~Arc(){
    delete startPoint;
    delete endPoint;
    delete centerPoint;
    delete body;
}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Arc::setupGPU() {
    this->body->setupGPU();
    this->centerPoint->setupGPU();
    if(!body->is_fullCircle()) { // arc full circle ise start ve end noktaları yok
        this->startPoint->setupGPU();
        this->endPoint->setupGPU();
    }
}

void Arc::clearGPU() {
    this->body->clearGPU();
    this->centerPoint->clearGPU();
    if(!body->is_fullCircle()){
        this->startPoint->clearGPU();
        this->endPoint->clearGPU();
    }
}

// Şekli çiz
void Arc::draw(GLuint shaderID) {
    this->body->draw(shaderID);
    this->centerPoint->draw(shaderID);
    if(!body->is_fullCircle()){ // arc full circle ise çizilecek başlangıç/bitiş noktaları yoktur!
        this->startPoint->draw(shaderID);
        this->endPoint->draw(shaderID);
    }
}

SelectionResult Arc::hitTest(float worldX, float worldY, float tolerance) {
    // Gizli yardımcı geometri seçilemez: görünmeyen bir şeyi tutup sürüklemek
    // ya da silmek kullanıcı için sebepsiz bir sürpriz olurdu (bkz.
    // Shape::showConstruction). Tek choke point: her mod bu yoldan geçiyor.
    if (!isVisible()) return SelectionResult{};
    SelectionResult result;

    if (!body->is_fullCircle()) {
        result = this->startPoint->hitTest(worldX, worldY, tolerance);
        if(result.part != ShapeType::NONE){
            result.bShape = this->startPoint;
            result.part = ShapeType::START_POINT;
            return result;
        }

        result = this->endPoint->hitTest(worldX, worldY, tolerance);
        if(result.part != ShapeType::NONE){
            result.bShape = this->endPoint;
            result.part = ShapeType::END_POINT;
            return result;
        }
    }

    result = this->centerPoint->hitTest(worldX, worldY, tolerance);
    if(result.part != ShapeType::NONE){
        result.bShape = this->centerPoint;
        result.part = ShapeType::CENTER_POINT_ARC;
        return result;
    }

    result = this->body->hitTest(worldX, worldY, tolerance);
    if(result.part != ShapeType::NONE){
        result.bShape = this->body;
        result.part = ShapeType::BODY_ARC;
        return result;
    }

    return result;
}

void Arc::updateFromGrip(ShapeType part, double newX, double newY, double offX, double offY){
    if (part == ShapeType::BODY_ARC) {
        // 1. Yeni merkez koordinatlarını hesapla (parmak + ofset)
        this->centerX = newX + offX;
        this->centerY = newY + offY;

        // 2. Geometriyi güncelle (Radius, StartAngle ve SweepAngle SABİT kalır)
        updateAllPoints();
    }
    else if(part == ShapeType::CENTER_POINT_ARC){
        this->centerX = newX;
        this->centerY = newY;

        updateAllPoints();
    }
    else if (part == ShapeType::START_POINT) {
        // Mevcut mutlak bitiş açısını (absolute end angle) koru
        double absoluteEndAngle = this->startAngle + this->sweepAngle;

        // Yeni başlangıç açısını parmağına göre hesapla
        double dx = newX - centerX;
        double dy = newY - centerY;
        this->startAngle = atan2(dy, dx);

        // Yarıçapı da parmağına göre güncelle (opsiyonel, istersen sabit tutabilirsin)
        this->radius = sqrt(dx * dx + dy * dy);

        // Sweep açısını, sabit kalan bitiş açısına göre yeniden hesapla
        this->sweepAngle = absoluteEndAngle - this->startAngle;

        //Her zaman pozitif yönde (CCW) çizim yapıyorsan normalize et
        while (this->sweepAngle <= 0) this->sweepAngle += 2.0 * M_PI;
        while (this->sweepAngle > 2.0 * M_PI) this->sweepAngle -= 2.0 * M_PI;

        updateAllPoints();
    }
    else if (part == ShapeType::END_POINT) {

        double dx = newX - centerX;
        double dy = newY - centerY;
        double absoluteEndAngle = atan2(dy, dx);

        // Yarıçapı da güncelle: START_POINT ile simetrik davranış
        // Bu olmadan bitiş noktası yayın kendi yarıçapı üzerine projeksiyon yapılır,
        // hedef koordinata ulaşılamaz — özellikle çakışık kısıtlamada kritik.
        this->radius = sqrt(dx * dx + dy * dy);

        this->sweepAngle = absoluteEndAngle - this->startAngle;

        // Pozitif yön normalizasyonu
        while (this->sweepAngle <= 0) this->sweepAngle += 2.0 * M_PI;
        while (this->sweepAngle > 2.0 * M_PI) this->sweepAngle -= 2.0 * M_PI;

        updateAllPoints();
    }
}

void Arc::updateAllPoints() {
    // Arc'ın kendi startX/Y, endX/Y değerlerini güncelle
    this->startX = centerX + radius * cos(startAngle);
    this->startY = centerY + radius * sin(startAngle);
    this->endX = centerX + radius * cos(startAngle + sweepAngle);
    this->endY = centerY + radius * sin(startAngle + sweepAngle);


    // 1. Merkez Noktasını Güncelle
    this->centerPoint->updatePosition(centerX, centerY);

    // 2. Başlangıç ve Bitiş Noktalarını Güncelle (tam daire ise nullptr olabilir)
    if (this->startPoint) this->startPoint->updatePosition(startX, startY);
    if (this->endPoint)   this->endPoint->updatePosition(endX, endY);

    // 4. Gövdeyi Güncelle
    this->body->setStartX(this->startX);
    this->body->setStartY(this->startY);
    this->body->setEndX(this->endX);
    this->body->setEndY(this->endY);
    this->body->setCenterX(this->centerX);
    this->body->setCenterY(this->centerY);
    this->body->setStartAngle(this->startAngle);
    this->body->setRadius(this->radius);
    this->body->setSweepAngle(this->sweepAngle);
    this->body->updateGeometry(centerX, centerY, radius, startAngle, sweepAngle);
}

void Arc::setRadiusKeepingAngles(double newRadius) {
    this->radius = newRadius;
    updateAllPoints();
}

void Arc::setSweepAngleKeepingStart(double newSweepRad) {
    this->sweepAngle = newSweepRad;
    updateAllPoints();
}

void Arc::setSweepAngleKeepingEnd(double newSweepRad) {
    this->startAngle = this->startAngle + this->sweepAngle - newSweepRad;
    this->sweepAngle = newSweepRad;
    updateAllPoints();
}

void Arc::setStartAngleKeepingSweep(double newStartRad) {
    this->startAngle = newStartRad;
    updateAllPoints();
}

json Arc::toJson() const {
    json j;
    j["type"] = "Arc";
    j["cx"] = centerX;
    j["cy"] = centerY;
    j["sx"] = startX;
    j["sy"] = startY;
    j["ex"] = endX;
    j["ey"] = endY;
    j["thickness"] = thickness;
    j["r"] = r;
    j["g"] = g;
    j["b"] = b;
    j["isConstruction"] = isConstruction;
    return j;
}

Arc* Arc::fromJson(const json& j) {
    return new Arc(j["cx"].get<double>(), j["cy"].get<double>(), j["sx"].get<double>(), j["sy"].get<double>(), j["ex"].get<double>(), j["ey"].get<double>(), j["thickness"], j["r"], j["g"], j["b"]);
}

IntersectionData Arc::getIntersectionData() const {
    IntersectionData d;
    d.category = CAT_ARC;
    d.arc = { body->getCenterX(), body->getCenterY(),
              body->getRadius(), body->getStartAngle(), body->getSweepAngle() };
    return d;
}

void Arc::getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const {
    outBodies.push_back(body);
    outPoints.push_back(centerPoint);
    if (!body->is_fullCircle()) {
        outPoints.push_back(startPoint);
        outPoints.push_back(endPoint);
    }
}