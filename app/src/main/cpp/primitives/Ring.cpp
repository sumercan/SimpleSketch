//
// Created by sumercan on 25.01.2026.
//

#include "Ring.h"
#include "Point.h"
#include "Utils.h"
#include <vector>
#include <cmath>

// Constructor
Basic_Ring::Basic_Ring(double x, double y, double radius, float thickness, int segments, float r, float g, float b) {
    this->x = x;
    this->y = y;
    this->radius = radius;
    this->thickness = thickness;
    this->segments = segments;
    this->r = r;
    this->g = g;
    this->b = b;

    this->shape_type = ShapeType::BODY_RING;
}

// GPU verilerini hazırla ve GPU'ya gönder
void Basic_Ring::initGPU() {
    releaseGPU();   // önceki VAO / VBO (bu bağlamınsa) silinir — bkz. BasicShape::releaseGPU

    std::vector<float> vertices;
    float startAngle = 0;
    float endAngle = 2 * M_PI;
    float angleStep = (endAngle - startAngle) /(float) segments;

    for (int i = 0; i <= segments; i++) {
        float angle = startAngle + (float) i * angleStep;
        float cosA = cos(angle);
        float sinA = sin(angle);

        // aPos: Yayın tam orta hattındaki koordinat
        float vx = (float)(x + radius * cosA);
        float vy = (float)(y + radius * sinA);

        // aNormal: Merkezden dışarıya doğru olan yön
        float nx = cosA;
        float ny = sinA;

        // Vertex 1: Üst (Normal yönü)
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, nx, ny});
        // Vertex 2: Alt (Normalin tersi yönü)
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, -nx, -ny});
    }

    // VAO ve VBO işlemleri...
    // Toplam nokta sayısı: (segments + 1) * 2
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    stampGPU();
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, (int) vertices.size() * (int) sizeof(float), vertices.data(), GL_DYNAMIC_DRAW);

    // Position (0) -> aPos
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*) nullptr);
    glEnableVertexAttribArray(0);
    // Position (1) -> aColor
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    // Position (2) -> aNormal
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glBindVertexArray(0);
}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Basic_Ring::setupGPU() {
    this->initGPU();
}

// GPU kaynaklarını temizle
void Basic_Ring::clearGPU() {
    releaseGPU();
}

// Şekli çiz
void Basic_Ring::draw(GLuint shaderID) {
    glUniform1i(glGetUniformLocation(shaderID, "uIsSelected"), isSelected);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstrained"), parent && parent->isFullyConstrained);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstruction"), parent && parent->isConstruction);
    glBindVertexArray(this->VAO);
    // Her segment için 2 nokta + kapanış için 2 nokta
    glDrawArrays(GL_TRIANGLE_STRIP, 0, (segments + 1) * 2);
    glBindVertexArray(0);
}


SelectionResult Basic_Ring::hitTest(float worldX, float worldY, float tolerance){
    SelectionResult result;

    // Gövde (Body) Kontrolü
    double dx = worldX - x;
    double dy = worldY - y;
    double dist = sqrt(dx * dx + dy * dy);

    // Radyal mesafe kontrolü (Çizginin kalınlığı kadar tolerans)
    if (std::fabs(dist - radius) <= tolerance) {
        result.bShape = this;
        result.part = ShapeType::BODY_RING;
        return result;
    }

    return result;
}

void Basic_Ring::updateGeometry(double cx, double cy, double newRadius) {
    this->x = cx;
    this->y = cy;
    this->radius = newRadius;

    std::vector<float> vertices;
    float startAngle = 0;
    float endAngle = 2 * M_PI;
    float angleStep = (endAngle - startAngle) /(float) segments;

    for (int i = 0; i <= segments; i++) {
        float angle = startAngle + (float) i * angleStep;

        // aPos: Yayın tam orta hattındaki koordinat
        float vx = (float)(x + radius * cos(angle));
        float vy = (float)(y + radius * sin(angle));

        // aNormal: Merkezden dışarıya doğru olan yön
        float nx = cos(angle);
        float ny = sin(angle);

        // Vertex 1: Üst (Normal yönü)
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, nx, ny});
        // Vertex 2: Alt (Normalin tersi yönü)
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, -nx, -ny});
    }

    if (VBO != 0) {
        glBindBuffer(GL_ARRAY_BUFFER, VBO);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (int) vertices.size() * (int) sizeof(float), vertices.data());
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }
}



// Constructor
Ring::Ring(double x, double y, double radius, float thickness, int segments, float r, float g, float b) {
    this->x = x;
    this->y = y;
    this->radius = radius;
    this->thickness = thickness;
    this->segments = segments;
    this->r = r;
    this->g = g;
    this->b = b;

    this->body = new Basic_Ring(this->x, this->y, this->radius, this->thickness,
                                this->segments, this->r, this->g, this->b);
    this->body->shape_type = ShapeType::BODY_RING;
    this->body->parent = this;

    this->centerPoint = new Basic_Point(this->x, this->y, this->r, this->g, this->b, this->thickness);
    this->centerPoint->shape_type = ShapeType::CENTER_POINT_RING;
    this->centerPoint->parent = this;
}

Ring::~Ring(){
    delete centerPoint;
    delete body;
}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Ring::setupGPU() {
    this->body->setupGPU();
    this->centerPoint->setupGPU();
}

void Ring::clearGPU() {
    this->body->clearGPU();
    this->centerPoint->clearGPU();
}

// Şekli çiz
void Ring::draw(GLuint shaderID) {
    this->body->draw(shaderID);
    this->centerPoint->draw(shaderID);
}

SelectionResult Ring::hitTest(float worldX, float worldY, float tolerance) {
    // Gizli yardımcı geometri seçilemez: görünmeyen bir şeyi tutup sürüklemek
    // ya da silmek kullanıcı için sebepsiz bir sürpriz olurdu (bkz.
    // Shape::showConstruction). Tek choke point: her mod bu yoldan geçiyor.
    if (!isVisible()) return SelectionResult{};
    SelectionResult result;

    result = this->centerPoint->hitTest(worldX, worldY, tolerance);
    if(result.part != ShapeType::NONE){
        result.bShape = this->centerPoint;
        result.part = ShapeType::CENTER_POINT_RING;
        return result;
    }

    result = this->body->hitTest(worldX, worldY, tolerance);
    if(result.part != ShapeType::NONE){
        result.bShape = this->body;
        result.part = ShapeType::BODY_RING;
        return result;
    }

    return result;
}

void Ring::updateFromGrip(ShapeType part, double newX, double newY, double offX, double offY) {
    if (part == ShapeType::CENTER_POINT_RING) {
        this->x = newX + offX;
        this->y = newY + offY;
        this->body->updateGeometry(this->x, this->y, this->radius);
        this->centerPoint->updatePosition(this->x, this->y);
    }
    else if (part == ShapeType::BODY_RING) {
        double dx = newX - this->x;
        double dy = newY - this->y;
        double newRadius = sqrt(dx * dx + dy * dy);
        this->radius = newRadius;
        this->body->updateGeometry(this->x, this->y, newRadius);
    }
}

void Ring::setRadiusKeepingCenter(double newRadius) {
    this->radius = newRadius;
    this->body->updateGeometry(this->x, this->y, newRadius);
}

json Ring::toJson() const {
    json j;
    j["type"] = "Ring";
    j["x"] = x;
    j["y"] = y;
    j["radius"] = radius;
    j["thickness"] = thickness;
    j["segments"] = segments;
    j["r"] = r;
    j["g"] = g;
    j["b"] = b;
    j["isConstruction"] = isConstruction;
    return j;
}

Ring* Ring::fromJson(const json& j) {
    return new Ring(j["x"].get<double>(), j["y"].get<double>(), j["radius"].get<double>(), j["thickness"], j["segments"], j["r"], j["g"], j["b"]);
}

IntersectionData Ring::getIntersectionData() const {
    IntersectionData d;
    d.category = CAT_RING;
    d.ring = { x, y, radius };
    return d;
}

void Ring::getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const {
    outBodies.push_back(body);
    outPoints.push_back(centerPoint);
}