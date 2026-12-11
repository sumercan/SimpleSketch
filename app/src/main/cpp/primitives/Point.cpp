//
// Created by sumercan on 24.01.2026.
//

#include "Point.h"
#include "Utils.h"

// Constructer
Basic_Point::Basic_Point(double x, double y, float r, float g, float b, float s) {
    this->x = x;
    this->y = y;
    this->r = r;
    this->g = g;
    this->b = b;
    this->size = s;

    this->shape_type = ShapeType::BODY_POINT;
}

// GPU verilerini hazırla ve GPU'ya gönder
void Basic_Point::initGPU() {
    releaseGPU();   // önceki VAO / VBO (bu bağlamınsa) silinir — bkz. BasicShape::releaseGPU

    // Veri Yapısı: Konum(3) + Renk(3)
    float vertexData[] = {
            (float)x, (float)y, 0.0f,  // Position
            r, g, b      // Color
    };

    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    stampGPU();

    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertexData), vertexData, GL_DYNAMIC_DRAW);

    // Konum Attribute
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    // Renk Attribute
    // Stride: 6 * sizeof(float) -> Bir sonraki köşeye gitmek için 6 birim atla
    // Offset: (void*)(3 * sizeof(float)) -> Renk verisi 3 birim sonra başlıyor
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);
}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Basic_Point::setupGPU() {
    this->initGPU();
}

// GPU kaynaklarını temizle
void Basic_Point::clearGPU() {
    releaseGPU();
}

// Noktayı çiz
void Basic_Point::draw(GLuint shaderID) {
    glUniform1i(glGetUniformLocation(shaderID, "uIsSelected"), isSelected);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstrained"), parent && parent->isFullyConstrained);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstruction"), parent && parent->isConstruction);
    // Türetilmiş kesişim noktası içi BOŞ halka olarak çizilir (bkz. fragment.glsl).
    // Her çizimde yazılır, çünkü uniform program nesnesinde KALICIdır — yazılmazsa
    // bir önceki noktanın değeri sızar.
    glUniform1i(glGetUniformLocation(shaderID, "uIsDerivedPoint"),
                parent && parent->isDerivedPoint);
    glBindVertexArray(this->VAO);
    glDrawArrays(GL_POINTS, 0, 1);
    glBindVertexArray(0);
}

void Basic_Point::updatePosition(double newX, double newY) {
    this->x = newX;
    this->y = newY;

    if (VBO != 0) {
        glBindVertexArray(VAO);
        glBindBuffer(GL_ARRAY_BUFFER, VBO);
        // Sadece koordinat kısmını (ilk 3 float) güncelliyoruz
        float newPos[] = { (float)x, (float)y, 0.0f, r, g, b};
        // glBufferSubData: Mevcut belleği silmez, sadece üstüne yazar
        glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(newPos), newPos);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindVertexArray(0); // Temizle
    }
}

SelectionResult Basic_Point::hitTest(float worldX, float worldY, float tolerance){
    SelectionResult result;

    double dx = worldX - x;
    double dy = worldY - y;

    double distSq = dx * dx + dy * dy; // karekök almak yavaş olduğu için kareler üzerinden git

    if (distSq <= (tolerance * tolerance)) {
        result.bShape = this;
        result.part = ShapeType::BODY_POINT;
        return result;
    }
    return result;
}


// Constructer
Point::Point(double x, double y, float r, float g, float b, float s) {
    this->x = x;
    this->y = y;
    this->r = r;
    this->g = g;
    this->b = b;
    this->size = s;

    this->body = new Basic_Point(this->x, this->y, this->r, this->g, this->b, this->size);
    this->body->parent = this;
}

Point::~Point(){delete body;}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Point::setupGPU() {
    this->body->setupGPU();
}

void Point::clearGPU() {
    this->body->clearGPU();
}

// Şekli çiz
void Point::draw(GLuint shaderID) {
    this->body->draw(shaderID);
}

SelectionResult Point::hitTest(float worldX, float worldY, float tolerance) {
    // Gizli yardımcı geometri seçilemez: görünmeyen bir şeyi tutup sürüklemek
    // ya da silmek kullanıcı için sebepsiz bir sürpriz olurdu (bkz.
    // Shape::showConstruction). Tek choke point: her mod bu yoldan geçiyor.
    if (!isVisible()) return SelectionResult{};
    return this->body->hitTest(worldX, worldY, tolerance);
}

void Point::updateFromGrip(ShapeType part, double newX, double newY, double offX, double offY){
    // Mantıksal alanlar (x,y) da güncellenmeli — sadece body'yi (GPU) güncellemek
    // ekranda doğru görünmesini sağlar ama toJson()/save() ve bu noktayı okuyan
    // sonraki kısıtlama işlemleri eski (donmuş) x,y'yi görür.
    this->x = newX + offX;
    this->y = newY + offY;
    this->body->updatePosition(this->x, this->y);
}

json Point::toJson() const {
    json j;
    j["type"] = "Point";
    j["x"] = x;
    j["y"] = y;
    j["r"] = r;
    j["g"] = g;
    j["b"] = b;
    j["s"] = size;
    j["isConstruction"] = isConstruction;
    return j;
}

Point* Point::fromJson(const json& j) {
    return new Point(j["x"].get<double>(), j["y"].get<double>(), j["r"], j["g"], j["b"], j["s"]);
}

IntersectionData Point::getIntersectionData() const {
    IntersectionData d;
    d.category = CAT_POINT;
    d.point = { x, y };
    return d;
}

void Point::getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const {
    outPoints.push_back(body);
}